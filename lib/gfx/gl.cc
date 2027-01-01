// Effects by OpenGL: programs, scratch textures with a limit, and the passes of the blur
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace gfx {

namespace {

// Names of glcorearb.h, which not every system has
enum : unsigned {
    kTriangles = 0x0004, kNoError = 0, kOutOfMemory = 0x0505,
    kCullFace = 0x0B44, kDepthTest = 0x0B71, kStencilTest = 0x0B90, kDither = 0x0BD0, kBlend = 0x0BE2, kScissorTest = 0x0C11,
    kUnpackSwapBytes = 0x0CF0, kUnpackLsbFirst = 0x0CF1, kUnpackRowLength = 0x0CF2, kUnpackSkipRows = 0x0CF3, kUnpackSkipPixels = 0x0CF4,
    kUnpackAlignment = 0x0CF5, kPackSwapBytes = 0x0D00, kPackLsbFirst = 0x0D01, kPackRowLength = 0x0D02, kPackSkipRows = 0x0D03,
    kPackSkipPixels = 0x0D04, kPackAlignment = 0x0D05, kMaxTextureSize = 0x0D33, kMaxViewportDims = 0x0D3A,
    kTexture2d = 0x0DE1, kUnsignedByte = 0x1401, kFloat = 0x1406, kHalfFloat = 0x140B, kRed = 0x1903, kRgba = 0x1908,
    kRenderer = 0x1F01, kVersion = 0x1F02, kLinear = 0x2601, kMagFilter = 0x2800, kMinFilter = 0x2801, kWrapS = 0x2802, kWrapT = 0x2803,
    kRgba8 = 0x8058, kClampToEdge = 0x812F, kR8 = 0x8229, kR16f = 0x822D, kTexture0 = 0x84C0,
    kArrayBuffer = 0x8892, kPixelPackBuffer = 0x88EB, kPixelUnpackBuffer = 0x88EC, kPixelPackBinding = 0x88ED, kPixelUnpackBinding = 0x88EF,
    kStaticDraw = 0x88E4, kRgba16f = 0x881A, kFragmentShader = 0x8B30, kVertexShader = 0x8B31, kCompileStatus = 0x8B81, kLinkStatus = 0x8B82,
    kShadingLanguageVersion = 0x8B8C, kFramebufferComplete = 0x8CD5, kColorAttachment0 = 0x8CE0, kFramebuffer = 0x8D40,
};

constexpr float  kCellSigma = 5.0f;      // a wider blur works on cells, at most this many for a sigma
constexpr int    kMaxPairs = 8;          // pairs of samples beside the middle one, enough for kCellSigma
constexpr int    kHalve = -1;            // in place of pairs: the pass to cells of twice the size
constexpr int    kMatrix = -2;           // and the colour matrix
constexpr int    kGrain = 64;            // sizes of scratch textures are rounded up to it, so that they are used again
constexpr uint64_t kKeepFrames = 60;     // a scratch texture that nobody uses

int version_hundreds(const char* s) {    // "3.30 NVIDIA" gives 330
    while (*s && (*s < '0' || *s > '9')) ++s;
    int major = 0, minor = 0, digits = 0;
    for (; *s >= '0' && *s <= '9'; ++s) major = major * 10 + (*s - '0');
    if (*s == '.')
        for (++s; *s >= '0' && *s <= '9' && digits < 2; ++s, ++digits) minor = minor * 10 + (*s - '0');
    return major * 100 + (digits == 1 ? minor * 10 : minor);
}

// A picture between two passes. Cell (i, j) covers the pixels from (ox + i * cx, oy + j * cy) on.
struct Level {
    unsigned tex = 0;
    uint32_t lease = 0;              // 0 for the source of the caller
    int      tex_w = 0, tex_h = 0;
    int      x = 0, y = 0;           // of cell (0, 0) in the texture
    int      n[2] = {0, 0};
    int64_t  o[2] = {0, 0};
    int64_t  c[2] = {1, 1};
    double   lo[2] = {-1e18, -1e18}, hi[2] = {1e18, 1e18}; // middle of the first and the last pixel, where an edge is repeated
};

// Variance in pixels that halving from cells of `from` pixels to those of `to`, by weights 1 3 3 1, and reading between them adds
double cell_variance(int64_t from, int64_t to) {
    const double a = static_cast<double>(from), b = static_cast<double>(to);
    const auto between = [](double c) { return c > 1.0 ? c * c / 6.0 : 0.0; };
    return (b * b - a * a) / 4.0 + between(b) - between(a);
}

class GlGpu final : public Gpu {
public:
    GlGpu(const GlTable& table, const Limits& limits) : gl(table), lim(limits) {}

    const Caps& caps() override {
        if (!_asked) ask();
        return _caps;
    }
    Status run(const Surface& src, const Area& area, const Effect* effects, size_t n, Image& out) override;
    Status store(const Image& image, const Surface& dst) override;
    void release(Image& image) override {
        give_back(image.lease);
        image = Image{};
    }
    void new_frame() override {
        ++_frame;
        _work = 0;
        for (size_t i = _scratch.size(); i-- > 0;)
            if (!_scratch[i].used && _scratch[i].last + kKeepFrames < _frame) drop(i);
    }
    size_t scratch_bytes() const override { return _bytes; }
    bool lost() override { return _lost = _lost || (gl.GetGraphicsResetStatus && gl.GetGraphicsResetStatus() != kNoError); }
    void forget() override;
    void release_all() override;
    const std::string& error() const override { return _error; }

private:
    struct Scratch {
        unsigned tex = 0, fbo = 0;
        int      w = 0, h = 0;
        Format   format = Format::Rgba8;
        size_t   bytes = 0;
        uint32_t lease = 0;
        uint64_t last = 0;
        bool     used = false;
        bool     half = false;
        bool     upload = false; // holds pictures of 8 bits from memory
    };
    struct Program {
        int      key = 0;
        unsigned name = 0;       // 0 if it did not compile
        int      tex = -1, texel = -1, map = -1, box = -1, dir = -1, tap = -1, matrix = -1;
        uint64_t last = 0;
    };

    void ask();
    Status run_chain(const Surface& src, const Area& area, const Effect* effects, size_t n, Image& out);
    Status try_blur(const Level& src, const Area& area, const Blur& b, Level& out);
    Status try_matrix(const Level& src, const Area& area, const Matrix& m, Level& out);
    Status pass(const Level& in, Level& out, int dir, const std::vector<float>& kernel, bool zero, const Matrix* matrix = nullptr);
    Status store_level(const Image& image, const Surface& dst);
    Status upload(const Surface& src, Level& out);
    void begin();
    void draw(const Program& p, unsigned tex, int tex_w, int tex_h, const double map[4], const double box[4]);
    const Program* program(int pairs, bool zero);
    unsigned compile(unsigned stage, const std::string& text);
    Scratch* take(int w, int h, Format format, bool upload, Status& why);
    void give_back(uint32_t lease);
    void drop(size_t i);
    bool spend(int64_t pixels, int reads);
    Level level_of(const Scratch& s) const {
        Level l;
        l.tex = s.tex, l.lease = s.lease, l.tex_w = s.w, l.tex_h = s.h;
        return l;
    }

    // Pixel storage and pixel buffers as in a new context while it lives
    struct PixelState {
        explicit PixelState(GlGpu& g) : gl(g.gl), buffers(g._version >= 210) {
            for (int i = 0; i < 12; ++i) {
                gl.GetIntegerv(kNames[i], &was[i]);
                gl.PixelStorei(kNames[i], i % 6 == 5 ? 1 : 0);
            }
            if (!buffers) return;
            gl.GetIntegerv(kPixelUnpackBinding, &unpack);
            gl.GetIntegerv(kPixelPackBinding, &pack);
            if (unpack) gl.BindBuffer(kPixelUnpackBuffer, 0);
            if (pack) gl.BindBuffer(kPixelPackBuffer, 0);
        }
        ~PixelState() {
            for (int i = 0; i < 12; ++i) gl.PixelStorei(kNames[i], was[i]);
            if (unpack) gl.BindBuffer(kPixelUnpackBuffer, static_cast<unsigned>(unpack));
            if (pack) gl.BindBuffer(kPixelPackBuffer, static_cast<unsigned>(pack));
        }
        PixelState(const PixelState&) = delete;
        PixelState& operator=(const PixelState&) = delete;
        static constexpr unsigned kNames[12] = {
            kUnpackSwapBytes, kUnpackLsbFirst, kUnpackRowLength, kUnpackSkipRows, kUnpackSkipPixels, kUnpackAlignment,
            kPackSwapBytes, kPackLsbFirst, kPackRowLength, kPackSkipRows, kPackSkipPixels, kPackAlignment};
        const GlTable& gl;
        bool buffers;
        int was[12]{}, unpack = 0, pack = 0;
    };

    GlTable     gl;
    Limits      lim;
    Caps        _caps;
    std::string _error;
    std::vector<Scratch> _scratch;
    std::vector<Program> _programs;
    unsigned _vertices = 0, _array = 0, _vertex_shader = 0, _store_fbo = 0;
    int      _version = 0, _glsl = 0;
    int      _max_w = 0, _max_h = 0;
    Format   _format = Format::Rgba8; // of the passes of this call
    size_t   _bytes = 0;
    uint64_t _frame = 0, _work = 0, _tick = 0;
    uint32_t _leases = 0;
    bool     _asked = false, _lost = false;
    bool     _half = false; // passes of this call keep 16 bit floats
};

void GlGpu::forget() {
    _scratch.clear();
    _programs.clear();
    _vertices = _array = _vertex_shader = _store_fbo = 0;
    _bytes = 0;
    _asked = _lost = false;
    _caps = Caps{};
}

void GlGpu::release_all() {
    while (!_scratch.empty()) drop(_scratch.size() - 1u);
    for (const Program& p : _programs) if (p.name) gl.DeleteProgram(p.name);
    if (_vertex_shader) gl.DeleteShader(_vertex_shader);
    if (_vertices) gl.DeleteBuffers(1, &_vertices);
    if (_array) gl.DeleteVertexArrays(1, &_array);
    if (_store_fbo) gl.DeleteFramebuffers(1, &_store_fbo);
    forget();
}

// Programs

unsigned GlGpu::compile(unsigned stage, const std::string& text) {
    std::string all = _glsl >= 330 ? "#version 330 core\n" : _glsl >= 130 ? "#version 130\n" : "#version 120\n";
    all += text;
    const unsigned sh = gl.CreateShader(stage);
    if (!sh) return 0;
    const char* at = all.c_str();
    const int len = static_cast<int>(all.size());
    gl.ShaderSource(sh, 1, &at, &len);
    gl.CompileShader(sh);
    int ok = 0;
    gl.GetShaderiv(sh, kCompileStatus, &ok);
    if (ok) return sh;
    char log[1024] = {};
    gl.GetShaderInfoLog(sh, sizeof(log) - 1, nullptr, log);
    _error = log;
    gl.DeleteShader(sh);
    return 0;
}

// Reads 2 * pairs + 1 places along a line, each between two samples, kHalve four around it, kMatrix one.
// `zero`: outside of the box is nothing, not its edge.
const GlGpu::Program* GlGpu::program(int pairs, bool zero) {
    const int key = pairs * 2 + (zero ? 1 : 0);
    for (Program& p : _programs)
        if (p.key == key) {
            p.last = ++_tick;
            return p.name ? &p : nullptr;
        }
    while (!_programs.empty() && _programs.size() >= std::max<size_t>(lim.programs, 1u)) {
        const auto oldest = std::min_element(_programs.begin(), _programs.end(), [](const Program& a, const Program& b) { return a.last < b.last; });
        if (oldest->name) gl.DeleteProgram(oldest->name);
        _programs.erase(oldest);
    }
    Program p;
    p.key = key;
    p.last = ++_tick;
    if (!_vertex_shader)
        _vertex_shader = compile(kVertexShader, std::string(_glsl >= 130 ? "in" : "attribute") + " vec2 a_pos;\nvoid main() { gl_Position = vec4(a_pos, 0.0, 1.0); }\n");
    const bool old = _glsl < 130;
    std::string fs = old ? "" : "out vec4 o_color;\n";
    fs += "uniform sampler2D u_tex;\n"
          "uniform vec2 u_texel;\n"  // size of a texel
          "uniform vec4 u_map;\n"    // from a pixel of the target to a texel: scale, offset
          "uniform vec4 u_box;\n"    // middle of the first and of the last texel of the picture
          "vec4 pick(vec2 p) {\n"
          "    vec4 c = ";
    fs += old ? "texture2D" : "texture";
    fs += "(u_tex, clamp(p, u_box.xy, u_box.zw) * u_texel);\n";
    if (zero)
        fs += "    vec2 part = clamp(p - u_box.xy + 1.0, 0.0, 1.0) * clamp(u_box.zw + 1.0 - p, 0.0, 1.0);\n"
              "    c *= part.x * part.y;\n";
    fs += "    return c;\n}\n";
    const std::string count = std::to_string(pairs + 1);
    if (pairs > 0 || pairs == kHalve) fs += "uniform vec2 u_dir;\n";
    if (pairs == kMatrix) fs += "uniform vec4 u_matrix[5];\n"; // its columns
    if (pairs > 0) fs += "uniform vec2 u_tap[" + count + "];\n"; // distance and weight
    fs += "void main() {\n    vec2 at = gl_FragCoord.xy * u_map.xy + u_map.zw;\n    vec4 sum = pick(at";
    fs += pairs == kHalve ? " + u_dir) + pick(at - u_dir) + pick(at + vec2(u_dir.x, -u_dir.y)) + pick(at - vec2(u_dir.x, -u_dir.y));\n    sum *= 0.25;\n" : ")";
    if (pairs != kHalve) fs += pairs > 0 ? " * u_tap[0].y;\n    for (int i = 1; i < " + count + "; ++i) {\n"
                      "        vec2 by = u_dir * u_tap[i].x;\n"
                      "        sum += (pick(at + by) + pick(at - by)) * u_tap[i].y;\n    }\n" : ";\n";
    if (pairs == kMatrix)
        fs += "    vec3 c = sum.a > 0.0 ? sum.rgb / sum.a : vec3(0.0);\n"
              "    sum = clamp(u_matrix[0] * c.r + u_matrix[1] * c.g + u_matrix[2] * c.b + u_matrix[3] * sum.a + u_matrix[4], 0.0, 1.0);\n"
              "    sum.rgb *= sum.a;\n";
    fs += old ? "    gl_FragColor = sum;\n}\n" : "    o_color = sum;\n}\n";
    if (const unsigned f = _vertex_shader ? compile(kFragmentShader, fs) : 0) {
        p.name = gl.CreateProgram();
        gl.AttachShader(p.name, _vertex_shader);
        gl.AttachShader(p.name, f);
        gl.BindAttribLocation(p.name, 0, "a_pos");
        gl.LinkProgram(p.name);
        gl.DeleteShader(f);
        int ok = 0;
        gl.GetProgramiv(p.name, kLinkStatus, &ok);
        if (!ok) {
            char log[1024] = {};
            gl.GetProgramInfoLog(p.name, sizeof(log) - 1, nullptr, log);
            _error = log;
            gl.DeleteProgram(p.name);
            p.name = 0;
        } else {
            p.tex = gl.GetUniformLocation(p.name, "u_tex");
            p.texel = gl.GetUniformLocation(p.name, "u_texel");
            p.map = gl.GetUniformLocation(p.name, "u_map");
            p.box = gl.GetUniformLocation(p.name, "u_box");
            p.dir = gl.GetUniformLocation(p.name, "u_dir");
            p.tap = gl.GetUniformLocation(p.name, "u_tap");
            p.matrix = gl.GetUniformLocation(p.name, "u_matrix");
        }
    }
    _programs.push_back(p);
    return p.name ? &_programs.back() : nullptr;
}

// Scratch textures

void GlGpu::drop(size_t i) {
    gl.DeleteFramebuffers(1, &_scratch[i].fbo);
    gl.DeleteTextures(1, &_scratch[i].tex);
    _bytes -= _scratch[i].bytes;
    _scratch.erase(_scratch.begin() + static_cast<ptrdiff_t>(i));
}

void GlGpu::give_back(uint32_t lease) {
    if (!lease) return;
    for (Scratch& s : _scratch) if (s.lease == lease) s.used = false;
}

// A texture of at least w x h to draw to, or to upload to. The pointer is valid until the next call.
GlGpu::Scratch* GlGpu::take(int w, int h, Format format, bool upload, Status& why) {
    if (w <= 0 || h <= 0 || w > _max_w || h > _max_h) {
        why = Status::TooLarge;
        return nullptr;
    }
    const int tw = std::min((w + kGrain - 1) / kGrain * kGrain, _max_w), th = std::min((h + kGrain - 1) / kGrain * kGrain, _max_h);
    const bool half = _half && !upload;
    size_t best = _scratch.size();
    for (size_t i = 0; i < _scratch.size(); ++i) {
        const Scratch& s = _scratch[i];
        // Not one that is much larger, which a small picture would keep from a large one
        if (s.used || s.format != format || s.upload != upload || s.half != half || s.w < tw || s.h < th || s.w > tw * 2 || s.h > th * 2) continue;
        if (best == _scratch.size() || s.bytes < _scratch[best].bytes) best = i;
    }
    if (best == _scratch.size()) {
        const size_t each = (format == Format::A8 ? 1u : 4u) * (half ? 2u : 1u);
        Scratch s;
        s.w = tw, s.h = th;
        s.format = format;
        s.upload = upload;
        s.half = half;
        s.bytes = static_cast<size_t>(tw) * static_cast<size_t>(th) * each;
        while (_bytes + s.bytes > lim.scratch_bytes) {
            size_t oldest = _scratch.size();
            for (size_t i = 0; i < _scratch.size(); ++i)
                if (!_scratch[i].used && (oldest == _scratch.size() || _scratch[i].last < _scratch[oldest].last)) oldest = i;
            if (oldest == _scratch.size()) {
                why = Status::TooLarge;
                return nullptr;
            }
            drop(oldest);
        }
        const PixelState pixels(*this);
        const bool one = format == Format::A8;
        const unsigned inner = half ? (one ? kR16f : kRgba16f) : one ? kR8 : _version >= 300 ? kRgba8 : kRgba;
        for (int i = 0; i < 8 && gl.GetError() != kNoError; ++i) {} // there are at most a few flags
        gl.GenTextures(1, &s.tex);
        gl.BindTexture(kTexture2d, s.tex);
        gl.TexParameteri(kTexture2d, kMinFilter, kLinear);
        gl.TexParameteri(kTexture2d, kMagFilter, kLinear);
        gl.TexParameteri(kTexture2d, kWrapS, kClampToEdge);
        gl.TexParameteri(kTexture2d, kWrapT, kClampToEdge);
        gl.TexImage2D(kTexture2d, 0, static_cast<int>(inner), tw, th, 0, one ? kRed : kRgba, half ? kHalfFloat : kUnsignedByte, nullptr);
        const bool made = gl.GetError() == kNoError;
        gl.GenFramebuffers(1, &s.fbo);
        gl.BindFramebuffer(kFramebuffer, s.fbo);
        gl.FramebufferTexture2D(kFramebuffer, kColorAttachment0, kTexture2d, s.tex, 0);
        _bytes += s.bytes;
        _scratch.push_back(s);
        if (!made || gl.CheckFramebufferStatus(kFramebuffer) != kFramebufferComplete) {
            drop(_scratch.size() - 1u);
            _error = "no texture to draw to";
            why = Status::Failed;
            return nullptr;
        }
        best = _scratch.size() - 1u;
    }
    Scratch& s = _scratch[best];
    if (++_leases == 0) ++_leases;
    s.lease = _leases;
    s.used = true;
    s.last = _frame;
    return &s;
}

bool GlGpu::spend(int64_t pixels, int reads) {
    const uint64_t work = static_cast<uint64_t>(pixels) * static_cast<uint64_t>(reads);
    if (_work + work > lim.frame_work) return false;
    _work += work;
    return true;
}

// Drawing

void GlGpu::begin() {
    if (!_vertices) {
        static constexpr float kCover[6] = {-1.0f, -1.0f, 3.0f, -1.0f, -1.0f, 3.0f};
        gl.GenBuffers(1, &_vertices);
        gl.BindBuffer(kArrayBuffer, _vertices);
        gl.BufferData(kArrayBuffer, sizeof(kCover), kCover, kStaticDraw);
    }
    if (gl.BindVertexArray && gl.GenVertexArrays) {
        const bool fresh = !_array;
        if (fresh) gl.GenVertexArrays(1, &_array);
        gl.BindVertexArray(_array);
        if (fresh) {
            gl.BindBuffer(kArrayBuffer, _vertices);
            gl.VertexAttribPointer(0, 2, kFloat, 0, 0, nullptr);
            gl.EnableVertexAttribArray(0);
        }
    } else {
        gl.BindBuffer(kArrayBuffer, _vertices);
        gl.VertexAttribPointer(0, 2, kFloat, 0, 0, nullptr);
        gl.EnableVertexAttribArray(0);
    }
    for (const unsigned cap : {kBlend, kScissorTest, kDepthTest, kStencilTest, kCullFace, kDither}) gl.Disable(cap);
    gl.ColorMask(1, 1, 1, 1);
    gl.ActiveTexture(kTexture0);
    if (gl.BindSampler) gl.BindSampler(0, 0);
}

void GlGpu::draw(const Program& p, unsigned tex, int tex_w, int tex_h, const double map[4], const double box[4]) {
    gl.BindTexture(kTexture2d, tex);
    gl.Uniform1i(p.tex, 0);
    gl.Uniform2f(p.texel, 1.0f / static_cast<float>(tex_w), 1.0f / static_cast<float>(tex_h));
    gl.Uniform4f(p.map, static_cast<float>(map[0]), static_cast<float>(map[1]), static_cast<float>(map[2]), static_cast<float>(map[3]));
    gl.Uniform4f(p.box, static_cast<float>(box[0]), static_cast<float>(box[1]), static_cast<float>(box[2]), static_cast<float>(box[3]));
    gl.DrawArrays(kTriangles, 0, 3);
}

// Draws `in` to the cells that `out` asks for, along axis `dir` through `kernel`, through `matrix`, or to larger cells without both.
Status GlGpu::pass(const Level& in, Level& out, int dir, const std::vector<float>& kernel, bool zero, const Matrix* matrix) {
    int pairs = matrix ? kMatrix : kernel.empty() ? kHalve : static_cast<int>(kernel.size()) / 2;
    if (pairs > 0) pairs = pairs <= 2 ? 2 : pairs <= 5 ? 5 : std::max(pairs, kMaxPairs); // few programs, also while sigma is animated
    if (pairs > kMaxPairs) return Status::Failed;
    const int64_t count = static_cast<int64_t>(out.n[0]) * out.n[1];
    if (out.n[0] > _max_w || out.n[1] > _max_h || count > lim.pixels) return Status::TooLarge;
    if (!spend(count, pairs == kHalve ? 4 : pairs < 0 ? 1 : 1 + 2 * pairs)) return Status::OverBudget;
    const Program* p = program(pairs, zero);
    if (!p) return Status::Failed;
    Status why = Status::Ok;
    const Scratch* to = take(out.n[0], out.n[1], _format, false, why);
    if (!to) return why;
    const Level made = level_of(*to);
    out.tex = made.tex, out.lease = made.lease, out.tex_w = made.tex_w, out.tex_h = made.tex_h;
    gl.BindFramebuffer(kFramebuffer, to->fbo);
    gl.Viewport(0, 0, out.n[0], out.n[1]);
    gl.UseProgram(p->name);
    if (pairs > 0) {
        float tap[(kMaxPairs + 1) * 2] = {0.0f, kernel[0]};
        for (size_t i = 1, k = 1; k < kernel.size(); ++i, k += 2) {
            const float a = kernel[k], b = k + 1 < kernel.size() ? kernel[k + 1] : 0.0f;
            tap[i * 2] = static_cast<float>(k) + (a + b > 0.0f ? b / (a + b) : 0.0f);
            tap[i * 2 + 1] = a + b;
        }
        gl.Uniform2fv(p->tap, pairs + 1, tap);
        gl.Uniform2f(p->dir, dir == 0 ? 1.0f : 0.0f, dir == 0 ? 0.0f : 1.0f);
    }
    if (pairs == kHalve) gl.Uniform2f(p->dir, out.c[0] > in.c[0] ? 0.75f : 0.0f, out.c[1] > in.c[1] ? 0.75f : 0.0f);
    if (matrix) {
        float columns[20];
        for (size_t i = 0; i < 20; ++i) columns[i % 5 * 4 + i / 5] = matrix->m[i];
        gl.Uniform4fv(p->matrix, 5, columns);
    }
    double map[4], box[4];
    const int at[2] = {in.x, in.y};
    for (int a = 0; a < 2; ++a) {
        map[a] = static_cast<double>(out.c[a]) / static_cast<double>(in.c[a]);
        map[a + 2] = static_cast<double>(out.o[a] - in.o[a]) / static_cast<double>(in.c[a]) + at[a];
        const double c = static_cast<double>(in.c[a]), o = static_cast<double>(in.o[a]);
        box[a] = at[a] + std::max(0.5, (in.lo[a] - o) / c);
        box[a + 2] = at[a] + std::min(in.n[a] - 0.5, (in.hi[a] - o) / c);
    }
    draw(*p, in.tex, in.tex_w, in.tex_h, map, box);
    return Status::Ok;
}

int64_t floor_div(int64_t a, int64_t b) { return a >= 0 ? a / b : -((b - 1 - a) / b); }

Status GlGpu::try_blur(const Level& src, const Area& area, const Blur& b, Level& out) {
    const bool zero = b.edge == Edge::Zero;
    // From some point on nothing changes any more
    const double sigma[2] = {std::min(static_cast<double>(b.sigma_x), 1e8), std::min(static_cast<double>(b.sigma_y), 1e8)};
    const int64_t from[2] = {area.x0, area.y0}, to[2] = {area.x1, area.y1};
    Level cur = src;
    int64_t cell[2];
    std::vector<float> kernel[2];
    for (int a = 0; a < 2; ++a) {
        cell[a] = src.c[a];
        if (!(sigma[a] > static_cast<double>(kNoBlur))) {
            kernel[a].assign(1, 1.0f);
            continue;
        }
        while (sigma[a] / static_cast<double>(cell[a]) > static_cast<double>(kCellSigma)) cell[a] *= 2;
        const double left = std::max(0.0, sigma[a] * sigma[a] - cell_variance(src.c[a], cell[a]));
        kernel[a] = blur_kernel(static_cast<float>(std::sqrt(left) / static_cast<double>(cell[a])), sigma[a] >= static_cast<double>(kBoxSigma));
        // Leaves out what the area does not depend on
        const int64_t reach = (static_cast<int64_t>(kernel[a].size()) + 4) * cell[a];
        const int64_t lo = std::clamp<int64_t>(floor_div(from[a] - reach - cur.o[a], cur.c[a]), 0, cur.n[a] - 1);
        const int64_t hi = std::clamp<int64_t>(floor_div(to[a] + reach - cur.o[a], cur.c[a]) + 1, lo + 1, cur.n[a]);
        cur.o[a] += lo * cur.c[a];
        (a == 0 ? cur.x : cur.y) += static_cast<int>(lo);
        cur.n[a] = static_cast<int>(hi - lo);
    }
    const auto step = [&](Level& next, int dir, const std::vector<float>& k) {
        const Status s = pass(cur, next, dir, k, zero);
        if (cur.lease != src.lease) give_back(cur.lease);
        if (s == Status::Ok) cur = next;
        return s;
    };
    // Halves until the kernel fits. The first and the last cell hold only what is outside, so that it stays apart from the edge.
    while (cur.c[0] < cell[0] || cur.c[1] < cell[1]) {
        Level next;
        for (int a = 0; a < 2; ++a) {
            next.o[a] = cur.o[a], next.c[a] = cur.c[a], next.n[a] = cur.n[a];
            if (cur.c[a] >= cell[a]) continue;
            const int64_t end = cur.o[a] + cur.n[a] * cur.c[a];
            next.c[a] = cur.c[a] * 2;
            next.o[a] = cur.o[a] - 2 * next.c[a];
            next.n[a] = static_cast<int>((end + cur.c[a] - next.o[a] + next.c[a] - 1) / next.c[a]) + 1;
        }
        if (const Status s = step(next, 0, {}); s != Status::Ok) return s;
    }
    for (int a = 0; a < 2; ++a) {
        Level next;
        for (int i = 0; i < 2; ++i) next.o[i] = cur.o[i], next.c[i] = cur.c[i], next.n[i] = cur.n[i];
        const int64_t extra = cur.c[a] > 1 ? 1 : 0; // to read between cells
        const int64_t lo = floor_div(from[a] - cur.o[a], cur.c[a]) - extra, hi = floor_div(to[a] - 1 - cur.o[a], cur.c[a]) + 1 + extra;
        if (hi - lo > _max_w) return Status::TooLarge;
        next.o[a] = cur.o[a] + lo * cur.c[a];
        next.n[a] = static_cast<int>(hi - lo);
        if (const Status s = step(next, a, kernel[a]); s != Status::Ok) return s;
    }
    out = cur;
    return Status::Ok;
}

Status GlGpu::try_matrix(const Level& src, const Area& area, const Matrix& m, Level& out) {
    const int64_t from[2] = {area.x0, area.y0}, to[2] = {area.x1, area.y1};
    bool zero = false;
    for (int a = 0; a < 2; ++a) {
        const int64_t extra = src.c[a] > 1 ? 1 : 0;
        const int64_t lo = floor_div(from[a] - src.o[a], src.c[a]) - extra, hi = floor_div(to[a] - 1 - src.o[a], src.c[a]) + 1 + extra;
        if (hi - lo > _max_w) return Status::TooLarge;
        out.c[a] = src.c[a];
        out.o[a] = src.o[a] + lo * src.c[a];
        out.n[a] = static_cast<int>(hi - lo);
        zero = zero || (src.c[a] == 1 && (lo < 0 || hi > src.n[a]));
    }
    return pass(src, out, 0, {}, zero, &m);
}

Status GlGpu::upload(const Surface& src, Level& out) {
    if (src.format == Format::RgbaF && !_half) return Status::Unsupported;
    if (src.format == Format::A8 && _version < 300) return Status::Unsupported;
    if (src.pitch < static_cast<size_t>(src.w) * pixel_bytes(src.format) || src.pitch % pixel_bytes(src.format) != 0) return Status::Failed;
    Status why = Status::Ok;
    const Scratch* s = take(src.w, src.h, src.format, src.format != Format::RgbaF, why);
    if (!s) return why;
    const PixelState pixels(*this);
    gl.BindTexture(kTexture2d, s->tex);
    gl.PixelStorei(kUnpackRowLength, static_cast<int>(src.pitch / pixel_bytes(src.format)));
    gl.TexSubImage2D(kTexture2d, 0, 0, 0, src.w, src.h, src.format == Format::A8 ? kRed : kRgba, src.format == Format::RgbaF ? kFloat : kUnsignedByte, src.pixels);
    out = level_of(*s);
    return Status::Ok;
}

Status GlGpu::run(const Surface& src, const Area& area, const Effect* effects, size_t n, Image& out) {
    out = Image{};
    if (src.empty() || area.empty() || n == 0) return Status::Failed;
    if (src.format == Format::A8 && std::any_of(effects, effects + n, [](const Effect& e) { return e.kind == Effect::Kind::Matrix; })) return Status::Failed;
    if (!caps().blur) return lost() ? Status::Lost : Status::Unsupported;
    const Status s = run_chain(src, area, effects, n, out);
    if (s != Status::TooLarge || !_half) return s;
    _half = false; // half the memory
    const Status again = run_chain(src, area, effects, n, out);
    _half = true;
    return again;
}

Status GlGpu::run_chain(const Surface& src, const Area& area, const Effect* effects, size_t n, Image& out) {
    begin();
    Level cur;
    if (src.texture) {
        cur.tex = static_cast<unsigned>(src.texture);
        cur.tex_w = src.tex_w, cur.tex_h = src.tex_h;
        cur.x = src.x, cur.y = src.y;
        gl.BindTexture(kTexture2d, cur.tex);
        gl.TexParameteri(kTexture2d, kMinFilter, kLinear);
        gl.TexParameteri(kTexture2d, kMagFilter, kLinear);
        gl.TexParameteri(kTexture2d, kWrapS, kClampToEdge);
        gl.TexParameteri(kTexture2d, kWrapT, kClampToEdge);
    } else if (const Status s = upload(src, cur); s != Status::Ok) {
        return s;
    }
    cur.n[0] = src.w, cur.n[1] = src.h;
    _format = src.format == Format::A8 ? Format::A8 : Format::Rgba8;
    int64_t more[2] = {0, 0}; // that the effects after this one read around the area
    for (size_t i = 1; i < n; ++i) more[0] += effects[i].reach_x(), more[1] += effects[i].reach_y();
    for (size_t i = 0; i < n; ++i) {
        const auto side = [](int64_t v) { return static_cast<int>(std::clamp<int64_t>(v, -(int64_t{1} << 30), int64_t{1} << 30)); };
        Area need{side(area.x0 - more[0]), side(area.y0 - more[1]), side(area.x1 + more[0]), side(area.y1 + more[1])};
        if (i + 1 < n && effects[i + 1].repeats()) {
            need.x0 = std::clamp(need.x0, 0, src.w - 1), need.x1 = std::clamp(need.x1, need.x0 + 1, src.w);
            need.y0 = std::clamp(need.y0, 0, src.h - 1), need.y1 = std::clamp(need.y1, need.y0 + 1, src.h);
        }
        Level next;
        const Status s = effects[i].kind == Effect::Kind::Matrix ? try_matrix(cur, need, effects[i].matrix, next) : try_blur(cur, need, effects[i].blur, next);
        give_back(cur.lease);
        if (s != Status::Ok) return s == Status::Failed && lost() ? Status::Lost : s;
        cur = next;
        if (i + 1 < n && effects[i + 1].repeats()) cur.lo[0] = cur.lo[1] = 0.5, cur.hi[0] = src.w - 0.5, cur.hi[1] = src.h - 0.5;
        if (i + 1 < n) more[0] -= effects[i + 1].reach_x(), more[1] -= effects[i + 1].reach_y();
    }
    out.texture = cur.tex;
    out.lease = cur.lease;
    out.tex_w = cur.tex_w, out.tex_h = cur.tex_h;
    out.format = _format;
    for (const Scratch& s : _scratch) if (s.lease == cur.lease) out.bytes = s.bytes;
    const auto place = [&](int a, int64_t px) {
        return static_cast<float>((static_cast<double>(px - cur.o[a]) / static_cast<double>(cur.c[a])) / (a == 0 ? cur.tex_w : cur.tex_h));
    };
    out.u0 = place(0, area.x0), out.u1 = place(0, area.x1);
    out.v0 = place(1, area.y0), out.v1 = place(1, area.y1);
    for (int a = 0; a < 2; ++a) {
        const float size = static_cast<float>(a == 0 ? cur.tex_w : cur.tex_h);
        out.uv_min[a] = 0.5f / size;
        out.uv_max[a] = (static_cast<float>(cur.n[a]) - 0.5f) / size;
    }
    return Status::Ok;
}

Status GlGpu::store(const Image& image, const Surface& dst) {
    if (!image.texture || dst.empty()) return Status::Failed;
    if (!caps().blur) return lost() ? Status::Lost : Status::Unsupported;
    return store_level(image, dst);
}

Status GlGpu::store_level(const Image& image, const Surface& dst) {
    begin();
    const int64_t count = static_cast<int64_t>(dst.w) * dst.h;
    if (dst.w > _max_w || dst.h > _max_h || count > lim.pixels) return Status::TooLarge;
    if (!spend(count, 1)) return Status::OverBudget;
    if (dst.pixels && (dst.format != image.format || dst.pitch < static_cast<size_t>(dst.w) * pixel_bytes(dst.format) || dst.pitch % pixel_bytes(dst.format) != 0))
        return Status::Failed;
    const Program* p = program(0, false);
    if (!p) return Status::Failed;
    uint32_t lease = 0;
    if (dst.texture) {
        if (!_store_fbo) gl.GenFramebuffers(1, &_store_fbo);
        gl.BindFramebuffer(kFramebuffer, _store_fbo);
        gl.FramebufferTexture2D(kFramebuffer, kColorAttachment0, kTexture2d, static_cast<unsigned>(dst.texture), 0);
        if (gl.CheckFramebufferStatus(kFramebuffer) != kFramebufferComplete) return lost() ? Status::Lost : Status::Failed;
    } else {
        Status why = Status::Ok;
        const Scratch* s = take(dst.w, dst.h, image.format, true, why); // of 8 bits, which every context can give back
        if (!s) return why;
        lease = s->lease;
        gl.BindFramebuffer(kFramebuffer, s->fbo);
    }
    gl.Viewport(dst.texture ? dst.x : 0, dst.texture ? dst.y : 0, dst.w, dst.h);
    gl.UseProgram(p->name);
    const double tw = image.tex_w, th = image.tex_h;
    double map[4] = {(image.u1 - image.u0) * tw / dst.w, (image.v1 - image.v0) * th / dst.h, image.u0 * tw, image.v0 * th};
    if (dst.texture) map[2] -= map[0] * dst.x, map[3] -= map[1] * dst.y;
    const double box[4] = {image.uv_min[0] * tw, image.uv_min[1] * th, image.uv_max[0] * tw, image.uv_max[1] * th};
    draw(*p, static_cast<unsigned>(image.texture), image.tex_w, image.tex_h, map, box);
    if (!dst.pixels) {
        gl.FramebufferTexture2D(kFramebuffer, kColorAttachment0, kTexture2d, 0, 0); // does not keep the texture of the caller
        return Status::Ok;
    }
    {
        const PixelState pixels(*this);
        gl.PixelStorei(kPackRowLength, static_cast<int>(dst.pitch / pixel_bytes(dst.format)));
        gl.ReadPixels(0, 0, dst.w, dst.h, dst.format == Format::A8 ? kRed : kRgba, kUnsignedByte, dst.pixels);
    }
    give_back(lease);
    return lost() ? Status::Lost : Status::Ok;
}

// What the context can do

void GlGpu::ask() {
    _asked = true;
    const auto text = [&](unsigned name) {
        const unsigned char* s = gl.GetString(name);
        return std::string(s ? reinterpret_cast<const char*>(s) : "");
    };
    _caps = Caps{};
    _caps.renderer = text(kRenderer);
    _caps.version = text(kVersion);
    if (_caps.version.empty() || _caps.version.find("OpenGL ES") != std::string::npos) {
        _error = "no desktop OpenGL";
        return;
    }
    _version = version_hundreds(_caps.version.c_str());
    _glsl = version_hundreds(text(kShadingLanguageVersion).c_str());
    if (_version < 210 || _glsl < 120) {
        _error = "OpenGL older than 2.1";
        return;
    }
    if (_version < 300) gl.GenVertexArrays = nullptr, gl.BindVertexArray = nullptr, gl.DeleteVertexArrays = nullptr;
    if (_version < 330) gl.BindSampler = nullptr;
    int side = 0, view[2] = {0, 0};
    gl.GetIntegerv(kMaxTextureSize, &side);
    gl.GetIntegerv(kMaxViewportDims, view);
    _max_w = std::min(side, view[0]);
    _max_h = std::min(side, view[1]);
    _caps.max_side = std::min(_max_w, _max_h);

    // Noise and hard edges through a small and a wide blur, with both kinds of edges
    constexpr int kW = 61, kH = 43;
    std::vector<uint8_t> noise(static_cast<size_t>(kW) * kH * 4u);
    uint32_t seed = 1;
    for (size_t i = 0; i < noise.size(); i += 4) {
        seed = seed * 1664525u + 1013904223u;
        const uint32_t a = (i / 4u) % kW < kW / 2 ? 255u : (seed >> 24);
        noise[i + 3] = static_cast<uint8_t>(a);
        for (size_t k = 0; k < 3; ++k) noise[i + k] = static_cast<uint8_t>(((seed >> (k * 8u)) & 255u) * a / 255u);
    }
    for (const bool half : {true, false}) {
        if (half && (_version < 300 || !lim.half_float)) continue;
        _caps.half_float = _half = half;
        _caps.blur_error = 0;
        bool ok = true;
        for (const Blur& b : {Blur{2.5f, 1.4f, Edge::Zero}, Blur{11.0f, 23.0f, Edge::Repeat}}) {
            std::vector<uint8_t> want = noise, got(noise.size());
            blur(Surface::memory(want.data(), kW, kH, Format::Rgba8), b);
            const Effect e = Effect::of(b);
            Image image;
            ok = run_chain(Surface::memory(noise.data(), kW, kH, Format::Rgba8), {0, 0, kW, kH}, &e, 1, image) == Status::Ok &&
                 store_level(image, Surface::memory(got.data(), kW, kH, Format::Rgba8)) == Status::Ok;
            release(image);
            if (!ok) break;
            for (size_t i = 0; i < got.size(); ++i) _caps.blur_error = std::max(_caps.blur_error, std::abs(static_cast<int>(got[i]) - static_cast<int>(want[i])));
        }
        _work = 0;
        _caps.blur = ok && _caps.blur_error <= (half ? 2 : 3);
        if (_caps.blur) return;
        if (ok) _error = "the test picture differs by " + std::to_string(_caps.blur_error);
        while (!_scratch.empty()) drop(_scratch.size() - 1u);
    }
}

} // namespace

bool GlTable::complete() const {
#define GFX_GL_HAS(r, n, a) if (!n) return false;
    GFX_GL_FUNCTIONS(GFX_GL_HAS)
#undef GFX_GL_HAS
    return true;
}

std::unique_ptr<Gpu> make_gl(const GlTable& table, const Limits& limits) {
    if (!table.complete()) return nullptr;
    return std::make_unique<GlGpu>(table, limits);
}

} // namespace gfx
