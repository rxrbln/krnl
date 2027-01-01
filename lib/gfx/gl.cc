// Effects by OpenGL: programs, scratch textures with a limit, and the passes of the blur
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl.h"
#include "pixel_numbers.h"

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
constexpr int    kCopy = -2;
constexpr int    kFlood = -3;
constexpr int    kPixel = -4;            // and below: effects of glsl/, in the order of kShaders
constexpr int    kGrain = 64;            // sizes of scratch textures are rounded up to it, so that they are used again
constexpr uint64_t kKeepFrames = 60;     // a scratch texture that nobody uses

#define GFX_SHADER(name, Name) &pixel::name##_shader,
const span::Shader* const kShaders[] = {GFX_PIXEL_EFFECTS(GFX_SHADER)};
#undef GFX_SHADER
#define GFX_INDEX(name, Name) k##Name,
enum class Pixel : int { GFX_PIXEL_EFFECTS(GFX_INDEX) };
#undef GFX_INDEX
constexpr int what_of(Pixel p) { return kPixel - static_cast<int>(p); }
constexpr int what_of(Blend b) { return what_of(Pixel::kMultiply) - static_cast<int>(b); }
static_assert(what_of(Blend::Overlay) == what_of(Pixel::kOverlay) && what_of(Blend::Luminosity) == what_of(Pixel::kLuminosity));
const span::Shader* shader_of(int what) { return what <= kPixel ? kShaders[kPixel - what] : nullptr; }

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

// Pixels from lo to before hi
struct Box {
    int64_t lo[2] = {0, 0}, hi[2] = {0, 0};
    bool empty() const { return hi[0] <= lo[0] || hi[1] <= lo[1]; }
    bool holds(const Box& b) const { return b.lo[0] >= lo[0] && b.lo[1] >= lo[1] && b.hi[0] <= hi[0] && b.hi[1] <= hi[1]; }
};
Box box_of(const Area& a) { return {{a.x0, a.y0}, {a.x1, a.y1}}; }
Box both(Box a, const Box& b) {
    for (int k = 0; k < 2; ++k) a.lo[k] = std::max(a.lo[k], b.lo[k]), a.hi[k] = std::min(a.hi[k], b.hi[k]);
    return a;
}
Box around(const Box& a, const Box& b) {
    if (a.empty()) return b;
    Box r = a;
    for (int k = 0; k < 2; ++k) r.lo[k] = std::min(a.lo[k], b.lo[k]), r.hi[k] = std::max(a.hi[k], b.hi[k]);
    return r;
}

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
    static constexpr int kInputs = 4; // pictures that a pass can read, as many as the tool of glsl/ takes
    struct Names { int tex = -1, texel = -1, map = -1, box = -1; };
    struct Program {
        int      key = 0;
        unsigned name = 0;       // 0 if it did not compile
        Names    in[kInputs];    // of the uniforms for each picture
        int      dir = -1, tap = -1, flood = -1;
        std::vector<int> numbers; // in the order of Shader::numbers
        uint64_t last = 0;
    };

    void ask();
    Status run_chain(const Surface& src, const Area& area, const Effect* effects, size_t n, Image& out);
    Status open(const Surface& src, Level& out);
    bool   try_graph();
    Status try_blur(const Level& src, const Box& area, const Blur& b, Level& out);
    Status single(int what, const Level& src, const Box& area, const void* numbers, Level& out);
    Status whole(int what, const Level* const* src, const Box& area, const void* numbers, Level& out);
    Status flood(const Box& area, const Flood& f, Level& out) { return whole(kFlood, nullptr, area, f.c, out); }
    Status flat(const Level& src, const Box& area, Level& out) {
        const Level* const in = &src;
        return whole(kCopy, &in, area, nullptr, out);
    }
    Status cut(Level& level, const Box& keep, const Box& need);
    Status pass(const Level& in, Level& out, int dir, const std::vector<float>& kernel, bool zero) {
        const Level* const from = &in;
        return draw_to(out, kernel.empty() ? kHalve : static_cast<int>(kernel.size()) / 2, &from, zero, dir, &kernel, nullptr);
    }
    Status draw_to(Level& out, int what, const Level* const* in, bool zero, int dir, const std::vector<float>* kernel, const void* numbers);
    Status store_level(const Image& image, const Surface& dst);
    Status upload(const Surface& src, Level& out);
    void begin();
    void picture(const Names& at, int unit, unsigned tex, int tex_w, int tex_h, const double map[4], const double box[4]);
    const Program* program(int what, bool zero);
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
    int      _graph = -1; // whether the test picture of graphs was right, -1 before the first
    bool     _half = false; // passes of this call keep 16 bit floats
};

void GlGpu::forget() {
    _scratch.clear();
    _programs.clear();
    _vertices = _array = _vertex_shader = _store_fbo = 0;
    _bytes = 0;
    _asked = _lost = false;
    _graph = -1;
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

// `what`: 2 * what + 1 places along a line, each between two samples, or kHalve, four around it, or one of the others above.
// `zero`: outside of the box is nothing, not its edge.
const GlGpu::Program* GlGpu::program(int what, bool zero) {
    const int pairs = what, key = what * 2 + (zero ? 1 : 0);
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
    const span::Shader* const shader = shader_of(what);
    const int inputs = shader ? shader->inputs : what == kFlood ? 0 : 1;
    for (int i = 0; i < inputs; ++i) {
        const std::string k = std::to_string(i);
        fs += "uniform sampler2D u_tex" + k + ";\n"
              "uniform vec2 u_texel" + k + ";\n"  // size of a texel
              "uniform vec4 u_map" + k + ";\n"    // from a pixel of the target to a texel: scale, offset
              "uniform vec4 u_box" + k + ";\n"    // middle of the first and of the last texel of the picture
              "vec4 pick" + k + "(vec2 p) {\n"
              "    vec4 c = " + (old ? "texture2D" : "texture") + "(u_tex" + k + ", clamp(p, u_box" + k + ".xy, u_box" + k + ".zw) * u_texel" + k + ");\n";
        if (zero)
            fs += "    vec2 part = clamp(p - u_box" + k + ".xy + 1.0, 0.0, 1.0) * clamp(u_box" + k + ".zw + 1.0 - p, 0.0, 1.0);\n"
                  "    c *= part.x * part.y;\n";
        fs += "    return c;\n}\nvec2 at" + k + "() { return gl_FragCoord.xy * u_map" + k + ".xy + u_map" + k + ".zw; }\n";
    }
    const std::string count = std::to_string(pairs + 1);
    if (shader) fs += shader->glsl;
    if (pairs > 0 || pairs == kHalve) fs += "uniform vec2 u_dir;\n";
    if (pairs > 0) fs += "uniform vec2 u_tap[" + count + "];\n"; // distance and weight
    if (what == kFlood) fs += "uniform vec4 u_flood;\n";
    fs += "void main() {\n";
    if (pairs == kHalve) {
        fs += "    vec2 at = at0();\n"
              "    vec4 sum = pick0(at + u_dir) + pick0(at - u_dir) + pick0(at + vec2(u_dir.x, -u_dir.y)) + pick0(at - vec2(u_dir.x, -u_dir.y));\n    sum *= 0.25;\n";
    } else if (pairs > 0) {
        fs += "    vec2 at = at0();\n"
              "    vec4 sum = pick0(at) * u_tap[0].y;\n    for (int i = 1; i < " + count + "; ++i) {\n"
              "        vec2 by = u_dir * u_tap[i].x;\n"
              "        sum += (pick0(at + by) + pick0(at - by)) * u_tap[i].y;\n    }\n";
    } else if (what == kFlood) {
        fs += "    vec4 sum = u_flood;\n";
    } else {
        std::string args;
        for (int i = 0; i < inputs; ++i) args += (i ? ", pick" : "pick") + std::to_string(i) + "(at" + std::to_string(i) + "())";
        fs += "    vec4 sum = " + (shader ? std::string(shader->name) + "(" + args + ")" : args) + ";\n";
    }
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
            const auto find = [&](const std::string& n) { return gl.GetUniformLocation(p.name, n.c_str()); };
            for (int i = 0; i < inputs; ++i) {
                const std::string k = std::to_string(i);
                p.in[i] = {find("u_tex" + k), find("u_texel" + k), find("u_map" + k), find("u_box" + k)};
            }
            p.dir = find("u_dir");
            p.tap = find("u_tap");
            p.flood = find("u_flood");
            for (int i = 0; shader && i < shader->count; ++i) p.numbers.push_back(find(shader->numbers[i].name));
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

void GlGpu::picture(const Names& at, int unit, unsigned tex, int tex_w, int tex_h, const double map[4], const double box[4]) {
    if (unit) gl.ActiveTexture(kTexture0 + static_cast<unsigned>(unit));
    if (unit && gl.BindSampler) gl.BindSampler(static_cast<unsigned>(unit), 0);
    gl.BindTexture(kTexture2d, tex);
    if (unit) gl.ActiveTexture(kTexture0);
    gl.Uniform1i(at.tex, unit);
    gl.Uniform2f(at.texel, 1.0f / static_cast<float>(tex_w), 1.0f / static_cast<float>(tex_h));
    gl.Uniform4f(at.map, static_cast<float>(map[0]), static_cast<float>(map[1]), static_cast<float>(map[2]), static_cast<float>(map[3]));
    gl.Uniform4f(at.box, static_cast<float>(box[0]), static_cast<float>(box[1]), static_cast<float>(box[2]), static_cast<float>(box[3]));
}

// Draws the cells that `out` asks for from `in` by program `what`: for a blur along axis `dir` through `kernel`, or halved on the
// axes where `out` has larger cells, else with the numbers of the effect, which lie as the tool of glsl/ has written them.
Status GlGpu::draw_to(Level& out, int what, const Level* const* in, bool zero, int dir, const std::vector<float>* kernel, const void* numbers) {
    const span::Shader* const shader = shader_of(what);
    const int inputs = shader ? shader->inputs : what == kFlood ? 0 : 1;
    if (what > 0) what = what <= 2 ? 2 : what <= 5 ? 5 : std::max(what, kMaxPairs); // few programs, also while sigma is animated
    if (what > kMaxPairs) return Status::Failed;
    const int64_t count = static_cast<int64_t>(out.n[0]) * out.n[1];
    if (out.n[0] > _max_w || out.n[1] > _max_h || count > lim.pixels) return Status::TooLarge;
    if (!spend(count, what == kHalve ? 4 : what < 0 ? std::max(1, inputs) : 1 + 2 * what)) return Status::OverBudget;
    const Program* p = program(what, zero);
    if (!p) return Status::Failed;
    Status why = Status::Ok;
    const Scratch* to = take(out.n[0], out.n[1], _format, false, why);
    if (!to) return why;
    const Level made = level_of(*to);
    out.tex = made.tex, out.lease = made.lease, out.tex_w = made.tex_w, out.tex_h = made.tex_h;
    gl.BindFramebuffer(kFramebuffer, to->fbo);
    gl.Viewport(0, 0, out.n[0], out.n[1]);
    gl.UseProgram(p->name);
    if (what > 0) {
        const std::vector<float>& k = *kernel;
        float tap[(kMaxPairs + 1) * 2] = {0.0f, k[0]};
        for (size_t i = 1, j = 1; j < k.size(); ++i, j += 2) {
            const float a = k[j], b = j + 1 < k.size() ? k[j + 1] : 0.0f;
            tap[i * 2] = static_cast<float>(j) + (a + b > 0.0f ? b / (a + b) : 0.0f);
            tap[i * 2 + 1] = a + b;
        }
        gl.Uniform2fv(p->tap, what + 1, tap);
        gl.Uniform2f(p->dir, dir == 0 ? 1.0f : 0.0f, dir == 0 ? 0.0f : 1.0f);
    }
    if (what == kHalve) gl.Uniform2f(p->dir, out.c[0] > in[0]->c[0] ? 0.75f : 0.0f, out.c[1] > in[0]->c[1] ? 0.75f : 0.0f);
    if (what == kFlood) gl.Uniform4fv(p->flood, 1, static_cast<const float*>(numbers));
    for (int i = 0; shader && i < shader->count; ++i) {
        const span::Number& u = shader->numbers[i];
        const float* v = reinterpret_cast<const float*>(static_cast<const char*>(numbers) + u.offset);
        const int at = p->numbers[static_cast<size_t>(i)];
        u.rows == 4 ? gl.Uniform4fv(at, u.count, v) : gl.Uniform2fv(at, u.count, v);
    }
    const auto bind = [&](const Names& names, int unit, const Level& l) {
        double map[4], box[4];
        const int at[2] = {l.x, l.y};
        for (int a = 0; a < 2; ++a) {
            const double c = static_cast<double>(l.c[a]), o = static_cast<double>(l.o[a]);
            map[a] = static_cast<double>(out.c[a]) / c;
            map[a + 2] = static_cast<double>(out.o[a] - l.o[a]) / c + at[a];
            box[a] = at[a] + std::max(0.5, (l.lo[a] - o) / c);
            box[a + 2] = at[a] + std::min(l.n[a] - 0.5, (l.hi[a] - o) / c);
        }
        picture(names, unit, l.tex, l.tex_w, l.tex_h, map, box);
    };
    for (int i = inputs; i-- > 0;) bind(p->in[i], i, *in[i]);
    gl.DrawArrays(kTriangles, 0, 3);
    return Status::Ok;
}

int64_t floor_div(int64_t a, int64_t b) { return a >= 0 ? a / b : -((b - 1 - a) / b); }

Status GlGpu::try_blur(const Level& src, const Box& area, const Blur& b, Level& out) {
    const bool zero = b.edge == Edge::Zero;
    // From some point on nothing changes any more
    const double sigma[2] = {std::min(static_cast<double>(b.sigma_x), 1e8), std::min(static_cast<double>(b.sigma_y), 1e8)};
    const int64_t *from = area.lo, *to = area.hi;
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

// One pixel from one, on the cells of `src`
Status GlGpu::single(int what, const Level& src, const Box& area, const void* numbers, Level& out) {
    bool zero = false;
    for (int a = 0; a < 2; ++a) {
        const int64_t extra = src.c[a] > 1 ? 1 : 0;
        const int64_t lo = floor_div(area.lo[a] - src.o[a], src.c[a]) - extra, hi = floor_div(area.hi[a] - 1 - src.o[a], src.c[a]) + 1 + extra;
        if (hi - lo > _max_w) return Status::TooLarge;
        out.c[a] = src.c[a];
        out.o[a] = src.o[a] + lo * src.c[a];
        out.n[a] = static_cast<int>(hi - lo);
        zero = zero || (src.c[a] == 1 && (lo < 0 || hi > src.n[a]));
    }
    const Level* const in = &src;
    return draw_to(out, what, &in, zero, 0, nullptr, numbers);
}

// One pixel from one of each picture, in full size
Status GlGpu::whole(int what, const Level* const* src, const Box& area, const void* numbers, Level& out) {
    for (int a = 0; a < 2; ++a) {
        if (area.hi[a] - area.lo[a] > _max_w) return Status::TooLarge;
        out.o[a] = area.lo[a], out.n[a] = static_cast<int>(area.hi[a] - area.lo[a]);
    }
    return draw_to(out, what, src, what != kFlood, 0, nullptr, numbers);
}

// Leaves nothing outside of `keep`. Without a pass if every cell is a pixel.
Status GlGpu::cut(Level& level, const Box& keep, const Box& need) {
    if (level.c[0] > 1 || level.c[1] > 1) {
        Level full;
        const Status s = flat(level, both(need, keep), full);
        if (s == Status::Ok) give_back(level.lease), level = full;
        return s;
    }
    for (int a = 0; a < 2; ++a) {
        const int64_t lo = std::clamp<int64_t>(keep.lo[a] - level.o[a], 0, level.n[a]), hi = std::clamp<int64_t>(keep.hi[a] - level.o[a], lo, level.n[a]);
        level.o[a] += lo;
        (a == 0 ? level.x : level.y) += static_cast<int>(lo);
        level.n[a] = static_cast<int>(hi - lo);
    }
    return Status::Ok;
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
    bool line = true, curves = false; // each step takes the one before, without any that the test picture of the blur does not show
    for (size_t i = 0; i < n; ++i) {
        const Effect& e = effects[i];
        if (e.kind == Effect::Kind::Caller) return Status::Unsupported;
        for (int k = 0; k < e.inputs(); ++k) if (e.input(k, i) == Effect::kBefore) return Status::Failed;
        if (src.format == Format::A8 && e.kind != Effect::Kind::Blur && e.kind != Effect::Kind::Offset) return Status::Failed;
        line = line && (e.kind == Effect::Kind::Blur || e.kind == Effect::Kind::Matrix);
        curves = curves || e.kind == Effect::Kind::Space;
    }
    if (!caps().blur) return lost() ? Status::Lost : Status::Unsupported;
    if (curves && !_half) return Status::Unsupported; // 8 bits do not hold dark colours in linear light
    if (!line && !try_graph()) return lost() ? Status::Lost : Status::Unsupported;
    const Status s = run_chain(src, area, effects, n, out);
    if (s != Status::TooLarge || !_half || curves) return s;
    _half = false; // half the memory
    const Status again = run_chain(src, area, effects, n, out);
    _half = true;
    return again;
}

Status GlGpu::open(const Surface& src, Level& cur) {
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
    return Status::Ok;
}

Status GlGpu::run_chain(const Surface& src, const Area& area, const Effect* effects, size_t n, Image& out) {
    begin();
    _format = src.format == Format::A8 ? Format::A8 : Format::Rgba8;
    const Box rect{{0, 0}, {src.w, src.h}};
    // From the last step to the first: which pixels of each result the others read, and who reads it last
    struct Need { Box all, kept; size_t last = 0; };
    // What a step reads for these pixels of its result
    const auto reads = [&rect](const Effect& e, Box b) {
        const int64_t reach[2] = {e.reach_x(), e.reach_y()}, by[2] = {e.kind == Effect::Kind::Offset ? e.offset.dx : 0, e.kind == Effect::Kind::Offset ? e.offset.dy : 0};
        for (int a = 0; a < 2; ++a) {
            constexpr int64_t kFar = int64_t{1} << 30;
            b.lo[a] = std::clamp(b.lo[a] - by[a] - reach[a], -kFar, kFar), b.hi[a] = std::clamp(b.hi[a] - by[a] + reach[a], -kFar, kFar);
            if (e.repeats()) b.lo[a] = std::clamp<int64_t>(b.lo[a], 0, rect.hi[a] - 1), b.hi[a] = std::clamp<int64_t>(b.hi[a], b.lo[a] + 1, rect.hi[a]);
        }
        return b;
    };
    std::vector<Need> need(n + 1); // [0] is the source
    need[n].all = box_of(area);
    need[n].last = n;
    for (size_t i = n; i-- > 0;) {
        const Effect& e = effects[i];
        Need& own = need[i + 1];
        own.kept = e.cut ? both(own.all, box_of(e.keep)) : own.all;
        if (own.kept.empty()) continue;
        const Box b = reads(e, own.kept);
        for (int k = 0; k < e.inputs(); ++k) {
            Need& from = need[static_cast<size_t>(e.input(k, i) + 1)];
            from.all = around(from.all, b);
            from.last = std::max(from.last, i);
        }
    }
    std::vector<Level> made(n + 1);
    Status s = open(src, made[0]);
    // Gives back what no step from `next` on reads. An offset shares the texture of what it moves.
    const auto free_until = [&](size_t next) {
        for (size_t i = 0; i < made.size(); ++i) {
            const uint32_t lease = made[i].lease;
            if (!lease || (next <= n && need[i].last >= next)) continue;
            made[i].lease = 0;
            if (std::none_of(made.begin(), made.end(), [&](const Level& l) { return l.lease == lease; })) give_back(lease);
        }
    };
    for (size_t i = 0; i < n && s == Status::Ok; ++i) {
        const Effect& e = effects[i];
        const Need& own = need[i + 1];
        if (own.all.empty()) continue; // nobody reads it
        Level& next = made[i + 1];
        if (own.kept.empty()) { // one pixel of nothing
            s = flood({{0, 0}, {1, 1}}, Flood{}, next);
            continue;
        }
        Level a = e.inputs() > 0 ? made[static_cast<size_t>(e.input(0, i) + 1)] : Level{};
        switch (e.kind) {
        case Effect::Kind::Blur:
            if (e.repeats()) for (int k = 0; k < 2; ++k) a.lo[k] = 0.5, a.hi[k] = static_cast<double>(rect.hi[k]) - 0.5;
            if (const Box held{{a.o[0], a.o[1]}, {a.o[0] + a.n[0] * a.c[0], a.o[1] + a.n[1] * a.c[1]}}, in = reads(e, own.kept); e.repeats() && !held.holds(in)) {
                Level full; // of a picture that was moved: beside it is nothing, not its edge
                s = flat(made[static_cast<size_t>(e.input(0, i) + 1)], in, full);
                std::copy(a.lo, a.lo + 2, full.lo), std::copy(a.hi, a.hi + 2, full.hi);
                if (s == Status::Ok) s = try_blur(full, own.kept, e.blur, next);
                give_back(full.lease);
                break;
            }
            s = try_blur(a, own.kept, e.blur, next);
            break;
        case Effect::Kind::Matrix: {
            const pixel::MatrixNumbers c = numbers_of(e.matrix);
            s = single(what_of(Pixel::kMatrix), a, own.kept, &c, next);
            break;
        }
        case Effect::Kind::Transfer: {
            const pixel::TransferNumbers c = numbers_of(e.transfer);
            s = single(what_of(Pixel::kTransfer), a, own.kept, &c, next);
            break;
        }
        case Effect::Kind::Space: s = single(what_of(e.space == Space::Linear ? Pixel::kTo_linear : Pixel::kTo_srgb), a, own.kept, nullptr, next); break;
        case Effect::Kind::Flood: s = flood(own.kept, e.flood, next); break;
        case Effect::Kind::Composite: {
            const pixel::CompositeNumbers c = numbers_of(e.composite);
            const Level* const two[2] = {&a, &made[static_cast<size_t>(e.input(1, i) + 1)]};
            s = whole(what_of(Pixel::kComposite), two, own.kept, &c, next);
            break;
        }
        case Effect::Kind::Blend: {
            const Level* const two[2] = {&a, &made[static_cast<size_t>(e.input(1, i) + 1)]};
            s = whole(what_of(e.blend), two, own.kept, nullptr, next);
            break;
        }
        case Effect::Kind::Caller: s = Status::Unsupported; break;
        case Effect::Kind::Offset:
            next = a;
            next.o[0] += e.offset.dx, next.o[1] += e.offset.dy;
            break;
        }
        if (s == Status::Ok && e.cut && !box_of(e.keep).holds(own.all)) {
            Level l = next;
            const bool shared = e.kind == Effect::Kind::Offset;
            if (shared) l.lease = 0; // belongs to what was moved
            s = cut(l, box_of(e.keep), own.all);
            if (shared && !l.lease) l.lease = next.lease;
            next = l;
        }
        free_until(i + 1);
    }
    Level& last = made[n];
    if (s == Status::Ok) { // the caller gets a texture of the library that holds the whole area
        Box held;
        for (int a = 0; a < 2; ++a) held.lo[a] = last.o[a], held.hi[a] = last.o[a] + last.n[a] * last.c[a];
        if (!last.lease || !held.holds(box_of(area))) {
            Level full;
            s = flat(last, box_of(area), full);
            give_back(last.lease);
            last = full;
        }
    }
    const Level cur = last;
    if (s == Status::Ok) last.lease = 0;
    free_until(n + 1);
    if (s != Status::Ok) return s == Status::Failed && lost() ? Status::Lost : s;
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
    const Program* p = program(kCopy, false);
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
    picture(p->in[0], 0, static_cast<unsigned>(image.texture), image.tex_w, image.tex_h, map, box);
    gl.DrawArrays(kTriangles, 0, 3);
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

// Noise and hard edges, for a small and a wide blur with both kinds of edges, and for a graph
constexpr int kW = 61, kH = 43;
std::vector<uint8_t> test_noise() {
    std::vector<uint8_t> noise(static_cast<size_t>(kW) * kH * 4u);
    uint32_t seed = 1;
    for (size_t i = 0; i < noise.size(); i += 4) {
        seed = seed * 1664525u + 1013904223u;
        const uint32_t a = (i / 4u) % kW < kW / 2 ? 255u : (seed >> 24);
        noise[i + 3] = static_cast<uint8_t>(a);
        for (size_t k = 0; k < 3; ++k) noise[i + k] = static_cast<uint8_t>(((seed >> (k * 8u)) & 255u) * a / 255u);
    }
    return noise;
}

int largest(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b) {
    int d = 0;
    for (size_t i = 0; i < a.size(); ++i) d = std::max(d, std::abs(static_cast<int>(a[i]) - static_cast<int>(b[i])));
    return d;
}

// A shadow beside a flood, in linear light if the textures hold it
bool GlGpu::try_graph() {
    if (_graph >= 0) return _graph != 0;
    _graph = 0;
    std::vector<Effect> g;
    g.push_back(_half ? Effect::of(Space::Linear) : Effect::of(Matrix{}));
    Matrix shade;
    for (float& v : shade.m) v = 0.0f;
    shade.m[4] = 0.8f, shade.m[9] = 0.3f, shade.m[18] = 0.9f;
    g.push_back(Effect::of(shade));
    g.push_back(Effect::of(Offset{5, -3}));
    g.back().cut = true;
    g.back().keep = {8, 2, 50, 40};
    g.push_back(Effect::of(Composite{}));
    g.back().in = 0, g.back().in2 = 2;
    g.push_back(Effect::of(Flood{{0.1f, 0.2f, 0.3f, 0.5f}}));
    g.back().cut = true;
    g.back().keep = {20, 10, 70, 30};
    g.push_back(Effect::of(Composite{Composite::Op::Arithmetic, {0.5f, 0.6f, 0.4f, 0.02f}}));
    g.back().in = 3, g.back().in2 = 4;
    if (_half) g.push_back(Effect::of(Space::Srgb));
    const std::vector<uint8_t> noise = test_noise();
    std::vector<uint8_t> want = noise, got(noise.size());
    apply(Surface::memory(want.data(), kW, kH, Format::Rgba8), g.data(), g.size());
    const uint64_t work = _work;
    Image image;
    const bool ok = run_chain(Surface::memory(const_cast<uint8_t*>(noise.data()), kW, kH, Format::Rgba8), {0, 0, kW, kH}, g.data(), g.size(), image) == Status::Ok &&
                    store_level(image, Surface::memory(got.data(), kW, kH, Format::Rgba8)) == Status::Ok;
    release(image);
    _work = work;
    const int off = ok ? largest(got, want) : 255;
    if (ok && off > (_half ? 2 : 4)) _error = "the test picture of graphs differs by " + std::to_string(off);
    _graph = ok && off <= (_half ? 2 : 4);
    return _graph != 0;
}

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

    const std::vector<uint8_t> noise = test_noise();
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
            ok = run_chain(Surface::memory(const_cast<uint8_t*>(noise.data()), kW, kH, Format::Rgba8), {0, 0, kW, kH}, &e, 1, image) == Status::Ok &&
                 store_level(image, Surface::memory(got.data(), kW, kH, Format::Rgba8)) == Status::Ok;
            release(image);
            if (!ok) break;
            _caps.blur_error = std::max(_caps.blur_error, largest(got, want));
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
