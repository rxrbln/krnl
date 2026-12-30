// gpu-srv 2D commands: fills, copies, composition and batched text on the pipe, driver hooks or the CPU
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gpu-srv/color_view.h"
#include "gpu-srv/draw2d_fs.h"
#include "core/mem.h"
#include "core/util/sw_2d.h"

namespace gpusrv {

uint64_t g_2d_hw = 0, g_2d_sw = 0;

using namespace gpu;
using abi::CompOp;
using abi::Fmt2d;
using abi::GpuCmdOp;
using abi::kPipeNone;
using abi::PipeFmt;
using draw2d::Cover;
using draw2d::Layout;
using draw2d::Out;
using draw2d::Source;
using draw2d::Variant;
using sw2d::Axis;
using sw2d::Glyph;
using sw2d::Paint;
using sw2d::Quad;

namespace {

constexpr uint32_t kTempAlign = 256;    // row pitch and base of server-made copies
constexpr double kPipeBias = 1.0 / 128; // nearest sampling: covers the interpolation error below a pixel boundary
constexpr uint32_t kRingBytes = 4u << 20;
constexpr int32_t kCpuPath = 1; // not executed: the CPU has to do it

// A surface as one command reads or writes it.
struct Surf {
    BoView v;
    Fmt2d fmt = Fmt2d::kNative;
    bool valid() const { return fmt != Fmt2d::kNative; }
    bool tiled() const { return v.tiled(); }
    const Fmt2dInfo& info() const { return fmt2d(fmt); }
    sw2d::Surf cpu() const { return {v.cpu, v.width, v.height, v.pitch, fmt}; }
};

struct Clip {
    int64_t x0 = 0, y0 = 0, x1 = 0, y1 = 0;
};

// ---- GPU resources, created on first use and kept for the life of the server ----

struct Program {
    uint32_t key = 0;
    shader::Module* ir = nullptr;
    pipe::Shader* hw = nullptr; // null: the driver cannot run it
};

// VRAM filled front to back; the start is reused once the GPU is idle.
struct Ring {
    uint64_t base = 0, head = 0;
};

struct Temp {
    uint64_t off = 0, bytes = 0;
};

struct Context {
    pipe::State st; // never shared with client pipe state
    abi::PipeCaps caps;
    Vec<Program> programs;
    Ring verts, uploads;
    Temp temp[2]; // copies of source and mask
    Vec<uint32_t> vtx;
    Vec<uint8_t> rows;
};
constinit Context* g_ctx = nullptr;

Context* context(fb::FbDev* dev) {
    // The driver can enable the pipe after the desktop starts. Do not cache its caps before then.
    if (!dev->pipe_draw) return nullptr;
    if (g_ctx) return g_ctx;
    if (!(g_ctx = make<Context>())) return nullptr;
    g_ctx->caps = {};
    if (dev->pipe_caps) dev->pipe_caps(dev, g_ctx->caps);
    return g_ctx;
}

void wait_idle(fb::FbDev* dev) {
    if (dev->hw_wait_idle && !dev->hw_lost) dev->hw_wait_idle(dev);
}

// Range of the ring for data no queued command references, aligned to a power of two; 0 when there is no VRAM for it.
uint64_t ring_alloc(fb::FbDev* dev, Ring& r, uint64_t bytes, uint64_t align) {
    if (bytes > kRingBytes) return 0;
    if (!r.base && !vram_alloc(dev, kRingBytes, r.base)) return r.base = 0;
    r.head = (r.head + align - 1) & ~(align - 1);
    if (r.head > kRingBytes || bytes > kRingBytes - r.head) {
        wait_idle(dev);
        r.head = 0;
    }
    const uint64_t at = r.base + r.head;
    r.head += bytes;
    return at;
}

// Writes whole words to a range without queued users.
bool fresh_write(fb::FbDev* dev, uint64_t off, const void* data, uint64_t bytes) {
    if (!dev->pipe_cpu_upload) return dev->pipe_write && dev->pipe_write(dev, off, data, static_cast<uint32_t>(bytes));
    volatile uint8_t* d = reinterpret_cast<volatile uint8_t*>(dev->pixels) + off;
    const auto* s = static_cast<const uint8_t*>(data);
    uint64_t i = 0;
    for (; i + 8 <= bytes; i += 8) {
        uint64_t w;
        __builtin_memcpy(&w, s + i, 8);
        *reinterpret_cast<volatile uint64_t*>(d + i) = w;
    }
    for (; i + 4 <= bytes; i += 4) {
        uint32_t w;
        __builtin_memcpy(&w, s + i, 4);
        *reinterpret_cast<volatile uint32_t*>(d + i) = w;
    }
    for (; i < bytes; ++i) d[i] = s[i];
    return true;
}

pipe::Shader* program(fb::FbDev* dev, Context& c, bool vertex, uint32_t key, const Variant* v, Layout layout,
                      const shader::Module** ir) {
    key |= vertex ? 1u << 31 : 0u;
    for (const Program& p : c.programs)
        if (p.key == key) return *ir = p.ir, p.hw;
    Program p;
    p.key = key;
    if (!(p.ir = make<shader::Module>())) return nullptr;
    if ((vertex ? draw2d::build_vs(layout, *p.ir) : draw2d::build_fs(*v, *p.ir)) && shader::validate(*p.ir) &&
        dev->pipe_shader_create)
        p.hw = dev->pipe_shader_create(dev, *p.ir);
    if (!c.programs.push(p)) {
        if (p.hw) dev->pipe_shader_destroy(dev, p.hw);
        destroy(p.ir);
        return nullptr;
    }
    return *ir = p.ir, p.hw;
}

// ---- surfaces as the pipe sees them ----

bool is_bytes24(const Surf& s) { return s.info().bpp == 24; }
// no GPU samples or renders it for 2D (X8B8G8R8: the 3D targets of Sun FFB/AFB, whose 2D has hooks of its own)
bool cpu_only(const Surf& s) {
    return (s.info().bpp == 8 && s.info().r.bits) || s.info().pipe == PipeFmt::kNone || s.info().pipe == PipeFmt::kX8B8G8R8Unorm;
}
// Texels of the pipe format per row: packed 24-bit pixels and 1 bpp rows are addressed as bytes.
uint32_t texels(const Fmt2dInfo& f, uint32_t w) { return f.bpp == 24 ? w * 3 : f.bpp == 1 ? (w + 7) / 8 : w; }

bool target_ok(const fb::FbDev* dev, const Context& c, const Surf& d) {
    if (dev->hw_lost || !dev->pipe_2d_pitch || !(dev->pipe_cpu_upload || dev->pipe_write) || !d.v.in_vram ||
        cpu_only(d))
        return false;
    const uint32_t bytes = pipe::fmt_info(d.info().pipe).bytes, w = texels(d.info(), d.v.width);
    if ((!d.tiled() && (d.v.pitch % dev->pipe_2d_pitch || d.v.pitch % bytes)) || w > c.caps.max_tex_size || d.v.height > c.caps.max_tex_size)
        return false;
    return !dev->pipe_2d_host || (d.v.width == dev->width && d.v.height == dev->height && d.v.pitch == dev->pitch &&
                                  d.info().pipe == PipeFmt::kB8G8R8A8Unorm);
}

uint64_t pipe_bytes(const BoView& v) { return v.tiled() ? v.color.bytes : uint64_t{v.pitch} * v.height; }

// Pixel rectangle of a surface the command reads.
struct Region {
    uint32_t x0 = 0xffffffffu, y0 = 0xffffffffu, x1 = 0, y1 = 0;
    void add(uint32_t ax0, uint32_t ay0, uint32_t ax1, uint32_t ay1) {
        x0 = ax0 < x0 ? ax0 : x0, y0 = ay0 < y0 ? ay0 : y0, x1 = ax1 > x1 ? ax1 : x1, y1 = ay1 > y1 ? ay1 : y1;
    }
    bool empty() const { return x0 >= x1 || y0 >= y1; }
    pipe::Rect rect() const { return {x0, y0, x1 - x0, y1 - y0}; }
};

// The two rectangles share memory. Equal layouts compare as rectangles, others by their row ranges; a tiled BO shares none.
bool overlaps(const Surf& a, const Region& ra, const Surf& b, const Region& rb) {
    if (a.v.in_vram != b.v.in_vram || ra.empty() || rb.empty() || ((a.tiled() || b.tiled()) && a.v.vram != b.v.vram)) return false;
    const uint64_t abase = a.v.in_vram ? a.v.vram : reinterpret_cast<uintptr_t>(a.v.cpu);
    const uint64_t bbase = b.v.in_vram ? b.v.vram : reinterpret_cast<uintptr_t>(b.v.cpu);
    if (abase == bbase && a.v.pitch == b.v.pitch && a.info().bpp == b.info().bpp)
        return ra.x0 < rb.x1 && rb.x0 < ra.x1 && ra.y0 < rb.y1 && rb.y0 < ra.y1;
    return abase + uint64_t{ra.y0} * a.v.pitch < bbase + uint64_t{rb.y1} * b.v.pitch &&
           bbase + uint64_t{rb.y0} * b.v.pitch < abase + uint64_t{ra.y1} * a.v.pitch;
}

// A sampled surface: the texture and the surface position of its first pixel.
struct Sampled {
    pipe::Texture tex;
    uint32_t x0 = 0, y0 = 0;
};

bool host_only(const fb::FbDev* dev, const BoView& v) {
    return dev->pipe_2d_host && v.in_vram && v.width == dev->width && v.height == dev->height;
}

// Makes the CPU view of a surface current: queued work finished, host copies fetched.
void cpu_view(fb::FbDev* dev, const BoView& v) {
    if (!v.in_vram) return;
    wait_idle(dev);
    if (host_only(dev, v) && dev->hw_sync_front)
        (void)dev->hw_sync_front(dev, static_cast<uint32_t>(v.vram), 0, 0, dev->width, dev->height);
}

// Rows of rectangle r of a tiled surface for the CPU, pitch bytes apart from its first pixel on, piece by piece through
// the driver's views
bool tiled_rows(fb::FbDev* dev, const Surf& s, const pipe::Rect& r, uint8_t* to, uint32_t pitch) {
    const uint32_t b = s.info().bpp / 8;
    return color_pieces(dev, s.v.color, r, [&](const pipe::Rect& p) {
        ColorView v;
        if (!v.open(dev, s.v.color, p, true)) return false;
        const sw2d::Surf from{v.at(), p.w * b, p.h, v.pitch(), Fmt2d::kA8},
            dst{to + size_t{p.y - r.y} * pitch + size_t{p.x - r.x} * b, p.w * b, p.h, pitch, Fmt2d::kA8};
        sw2d::copy(dst, 0, 0, from, 0, 0, p.w * b, p.h);
        return v.close(false);
    });
}

bool temp_reserve(fb::FbDev* dev, Temp& t, uint64_t bytes, uint64_t align) {
    if (t.bytes >= bytes && !(t.off & (align - 1u))) return true;
    wait_idle(dev);
    if (t.bytes) vram_free(t.off, t.bytes);
    t.bytes = 0;
    bytes = (bytes + 0xffff) & ~uint64_t{0xffff};
    if (!vram_alloc(dev, bytes, t.off, align)) return false;
    t.bytes = bytes;
    return true;
}

// Copies region r of s into a texture the driver can sample: on the GPU when it holds the surface, else by upload.
bool staged(fb::FbDev* dev, Context& c, Temp& temp, const Surf& s, Region r, Sampled& out) {
    const Fmt2dInfo& f = s.info();
    if (f.bpp == 1) r.x0 &= ~7u;
    const uint32_t bytes = pipe::fmt_info(f.pipe).bytes, h = r.y1 - r.y0;
    const uint32_t x0 = f.bpp == 1 ? r.x0 / 8 : texels(f, r.x0), w = texels(f, r.x1 - r.x0), row = w * bytes;
    pipe::Texture t;
    t.fmt = f.pipe, t.width = w, t.height = h;
    pipe::Surface ts;
    ts.fmt = f.pipe, ts.width = w, ts.height = h;
    uint64_t size = dev->pipe_tex_size && !dev->pipe_tex_linear ? dev->pipe_tex_size(dev, t) : 0;
    const bool laid_out = size != 0;
    if (laid_out) {
        t.driver_layout = true;
        ts.tex_width = w, ts.tex_height = h, ts.use = t.use;
    } else if (dev->pipe_tex_linear) {
        ts.pitch = t.pitch = (row + kTempAlign - 1) & ~(kTempAlign - 1), size = uint64_t{t.pitch} * h;
    } else { // drivers that keep a copy per texture size see few different ones
        t.width = t.height = 64;
        while (t.width < w) t.width *= 2;
        while (t.height < h) t.height *= 2;
        ts.pitch = t.width * bytes, size = uint64_t{ts.pitch} * t.height;
    }
    if (!size || size > 0xffffffffu) return false;
    out.x0 = r.x0, out.y0 = r.y0;
    const bool small = dev->pipe_tex_linear && !s.v.in_vram && size <= kRingBytes / 4;
    if (small) {
        if (!(t.mem.vram = ring_alloc(dev, c.uploads, size, kTempAlign))) return false;
    } else {
        pipe::Texture lt = t;
        lt.driver_layout = laid_out;
        const uint64_t align = gpusrv::layout_align(dev, lt);
        if (!align || !temp_reserve(dev, temp, size, align)) return false;
        t.mem.vram = temp.off;
    }
    t.mem.size = size;
    ts.mem = t.mem;
    out.tex = t;
    if (s.v.in_vram && !dev->pipe_2d_host && dev->pipe_blit) {
        pipe::Surface ss;
        ss.fmt = f.pipe, ss.width = texels(f, s.v.width), ss.height = s.v.height, ss.pitch = s.v.pitch;
        ss.mem = {s.v.vram, pipe_bytes(s.v)}, ss.tiling = s.v.color.tiling;
        if (dev->pipe_blit(dev, ts, {0, 0, w, h}, ss, {x0, r.y0, w, h}, abi::PipeFilter::kNearest, false, false))
            return true;
    }
    cpu_view(dev, s.v);
    if (!small && dev->pipe_cpu_upload) wait_idle(dev); // the copy may still be in use
    const uint32_t pitch = laid_out ? row : ts.pitch;
    if (!c.rows.resize(size_t{pitch} * h)) return false;
    if (s.tiled()) {
        if (!tiled_rows(dev, s, r.rect(), c.rows.data(), pitch)) return false;
    } else {
        sw2d::Surf from = s.cpu(), to{c.rows.data(), w, h, pitch, Fmt2d::kA8};
        from.fmt = Fmt2d::kA8; // byte copy
        sw2d::copy(to, 0, 0, from, x0 * bytes, r.y0, row, h);
    }
    if (laid_out) return dev->pipe_tex_write && dev->pipe_tex_write(dev, t, 0, 0, 0, 0, w, h, c.rows.data());
    return fresh_write(dev, t.mem.vram, c.rows.data(), uint64_t{pitch} * h);
}

bool sampled(fb::FbDev* dev, Context& c, Temp& temp, const Surf& s, const Region& r, const Surf& d, const Region& dr,
             Sampled& out) {
    const Fmt2dInfo& f = s.info();
    const uint32_t bytes = pipe::fmt_info(f.pipe).bytes, w = texels(f, s.v.width), max = c.caps.max_tex_size;
    if (cpu_only(s)) return false;
    if (dev->pipe_tex_linear && s.v.in_vram && w <= max && s.v.height <= max &&
        (s.tiled() || (!(s.v.pitch % dev->pipe_2d_pitch) && !(s.v.pitch % bytes))) && !overlaps(s, r, d, dr)) {
        out.tex.fmt = f.pipe, out.tex.width = w, out.tex.height = s.v.height, out.tex.pitch = s.v.pitch;
        out.tex.mem = {s.v.vram, pipe_bytes(s.v)}, out.tex.tiling = s.v.color.tiling;
        out.x0 = out.y0 = 0;
    } else if (texels(f, r.x1 - r.x0) > max || r.y1 - r.y0 > max || !staged(dev, c, temp, s, r, out)) {
        return false;
    }
    // absent channels: alpha reads 1, the colour of alpha formats 0
    uint8_t* z = out.tex.swizzle;
    if (f.bpp == 8) z[0] = z[1] = z[2] = abi::kPipeSwz0, z[3] = abi::kPipeSwzR;
    if (f.bpp > 8 && f.bpp != 24) {
        z[0] = f.swap_rb ? abi::kPipeSwzB : abi::kPipeSwzR, z[2] = f.swap_rb ? abi::kPipeSwzR : abi::kPipeSwzB;
        if (!f.a.bits) z[3] = abi::kPipeSwz1;
    }
    return true;
}

void bind(Context& c, uint32_t unit, const Sampled& s, bool linear) {
    pipe::TexBinding& b = c.st.tex[1][unit];
    b = {};
    b.tex = s.tex;
    b.samp.wrap[0] = b.samp.wrap[1] = b.samp.wrap[2] = abi::PipeWrap::kClampToEdge;
    b.samp.min = b.samp.mag = linear ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest;
    b.samp.mip = abi::PipeMipFilter::kNone;
    b.samp.min_lod = b.samp.max_lod = 0.0f;
}

// ---- blending ----

using Bf = abi::PipeBlendFactor;
struct OpFactors {
    Bf s, d;
};
constexpr OpFactors kOps[] = {
    {Bf::kZero, Bf::kZero},
    {Bf::kOne, Bf::kZero},
    {Bf::kZero, Bf::kOne},
    {Bf::kOne, Bf::kOneMinusSrcAlpha},
    {Bf::kOneMinusDstAlpha, Bf::kOne},
    {Bf::kDstAlpha, Bf::kZero},
    {Bf::kZero, Bf::kSrcAlpha},
    {Bf::kOneMinusDstAlpha, Bf::kZero},
    {Bf::kZero, Bf::kOneMinusSrcAlpha},
    {Bf::kDstAlpha, Bf::kOneMinusSrcAlpha},
    {Bf::kOneMinusDstAlpha, Bf::kSrcAlpha},
    {Bf::kOneMinusDstAlpha, Bf::kOneMinusSrcAlpha},
    {Bf::kOne, Bf::kOne},
};
static_assert(sizeof(kOps) / sizeof(kOps[0]) == static_cast<uint32_t>(CompOp::kCount));

pipe::Blend blend_state(CompOp op, const Fmt2dInfo& f) {
    pipe::Blend b;
    OpFactors o = kOps[static_cast<uint32_t>(op)];
    if (!f.a.bits) { // destination alpha is 1
        if (o.s == Bf::kDstAlpha) o.s = Bf::kOne;
        if (o.s == Bf::kOneMinusDstAlpha) o.s = Bf::kZero;
    } else if (f.bpp == 8) { // alpha lives in the red channel
        if (o.s == Bf::kDstAlpha) o.s = Bf::kDstColor;
        if (o.s == Bf::kOneMinusDstAlpha) o.s = Bf::kOneMinusDstColor;
    }
    b.enable = op != CompOp::kSrc;
    b.src_rgb = b.src_a = o.s, b.dst_rgb = b.dst_a = o.d;
    return b;
}

// ---- draws ----

uint32_t f_le(double v) {
    const auto f = static_cast<float>(v);
    uint32_t u;
    __builtin_memcpy(&u, &f, 4);
    return abi::cpu_to_le32(u);
}

struct Pass {
    fb::FbDev* dev;
    Context& c;
    const Surf& d;
    Variant v;
    Layout layout;
    uint32_t cb[12] = {}; // c0 colour, c1 source scale and straight alpha, c2 mask scale
    uint32_t stride = 0;
    uint64_t done = 0; // vertices drawn

    Pass(fb::FbDev* device, Context& ctx, const Surf& dst, const Variant& var, Layout l, CompOp op)
        : dev(device), c(ctx), d(dst), v(var), layout(l), stride(draw2d::vertex_bytes(l)) {
        const Fmt2dInfo& f = d.info();
        v.out = f.bpp == 24 ? Out::kBytes24 : f.bpp == 8 ? Out::kAlpha : f.swap_rb ? Out::kBgra : Out::kRgba;
        v.dst_bgr = f.bpp == 24 && f.swap_rb;
        pipe::State& st = c.st;
        pipe::Surface& t = st.color[0];
        t = {};
        t.fmt = f.pipe, t.width = texels(f, d.v.width), t.height = d.v.height, t.pitch = d.v.pitch;
        t.mem = {d.v.vram, pipe_bytes(d.v)}, t.tiling = d.v.color.tiling;
        st.ncolor = 1;
        st.vp = {0, 0, static_cast<float>(t.width), static_cast<float>(t.height), 0, 1};
        st.rs.flags = abi::kPipeRsFrontCcw;
        st.blend[0] = blend_state(op, f);
        st.nattrib = draw2d::attr_count(layout);
        for (uint32_t a = 0; a < st.nattrib; ++a) {
            const bool colour = layout == Layout::kText && a;
            st.attrib[a].location = static_cast<uint8_t>(a), st.attrib[a].slot = 0;
            st.attrib[a].fmt = colour ? PipeFmt::kR8G8B8A8Unorm : PipeFmt::kR32G32B32A32Float;
            st.attrib[a].offset = colour ? 12 + 4 * a : 16 * a;
        }
        st.cb[1][0] = {};
        st.cb[1][0].cpu = reinterpret_cast<const uint8_t*>(cb), st.cb[1][0].bytes = sizeof(cb);
        st.tex[1][0] = st.tex[1][1] = {};
        c.vtx.clear();
    }
    ~Pass() { c.st.cb[1][0] = {}; }

    float ndc_x(uint32_t x) const { return static_cast<float>(2.0 * x / d.v.width - 1.0); }
    float ndc_y(uint32_t y) const { return static_cast<float>(2.0 * y / d.v.height - 1.0); }

    // Resolve the programs before collecting vertices.
    bool ready() {
        c.st.vs = program(dev, c, true, static_cast<uint32_t>(layout), nullptr, layout, &c.st.vs_ir);
        c.st.fs = program(dev, c, false, v.key(), &v, layout, &c.st.fs_ir);
        c.st.vb[0] = {};
        c.st.vb[0].stride = stride;
        return c.st.vs && c.st.fs;
    }

    // Draws the collected vertices (whole rectangles).
    bool flush() {
        const uint64_t bytes = c.vtx.size() * 4;
        if (!bytes) return true;
        const uint64_t off = ring_alloc(dev, c.verts, bytes, 64);
        bool ok = off && fresh_write(dev, off, c.vtx.data(), bytes);
        if (ok) {
            c.st.vb[0].mem = {off, bytes};
            c.st.dirty = pipe::kDirtyAll;
            pipe::Draw dr;
            dr.count = static_cast<uint32_t>(bytes / stride);
            // Drivers such as RDNA validate the vertex buffer range as part of the draw.
            // Probe the actual batch only after binding its slice of the ring.
            if (dev->pipe_draw_supported) {
                dr.supported = dev->pipe_draw_supported(dev, c.st, dr);
                ok = dr.supported;
            }
            if (ok) ok = dev->pipe_draw(dev, c.st, dr);
            if (ok) done += dr.count;
        }
        c.vtx.clear();
        return ok;
    }

    // Two triangles from four corners of `stride` bytes: top left, top right, bottom left, bottom right.
    bool rect(const uint32_t* corner) {
        if (c.vtx.size() * 4 + 6 * stride > kRingBytes / 4 && !flush()) return false;
        static constexpr uint8_t kOrder[6] = {0, 1, 2, 2, 1, 3};
        const uint32_t words = stride / 4;
        for (const uint8_t k : kOrder)
            if (!c.vtx.append(corner + k * words, words)) return false;
        return true;
    }

    // Nothing was drawn yet: the CPU may take over, otherwise the command failed half way.
    int32_t failed() const { return done ? abi::kErrIo : kCpuPath; }
};

void put_bounds(uint32_t* w, const Axis a[2], const Sampled& s) {
    w[0] = f_le(a[0].lo + 0.5 - s.x0), w[1] = f_le(a[1].lo + 0.5 - s.y0);
    w[2] = f_le(a[0].hi - 0.5 - s.x0), w[3] = f_le(a[1].hi - 0.5 - s.y0);
}

// Positions at the left or right (top or bottom) edge of the clipped rectangle.
double edge(const Axis& a, uint32_t n, bool far, uint32_t origin, double bias) {
    return a.u0 + a.du * (far ? n - 0.5 : -0.5) - origin + bias;
}

Region read_region(const Quad* q, size_t n, bool mask) {
    Region r;
    for (size_t i = 0; i < n; ++i) {
        const Axis* a = mask ? q[i].m : q[i].s;
        r.add(static_cast<uint32_t>(a[0].lo), static_cast<uint32_t>(a[1].lo), static_cast<uint32_t>(a[0].hi),
              static_cast<uint32_t>(a[1].hi));
    }
    return r;
}

int32_t composite_pipe(fb::FbDev* dev, const Surf& d, const Paint& p, const Surf& src, const Surf& mask, const Quad* q,
                       size_t n, const Region& dr) {
    Context* cp = context(dev);
    if (!cp || !target_ok(dev, *cp, d)) return kCpuPath;
    Context& c = *cp;
    const bool straight = p.flags & abi::kCompStraight, linear = p.flags & abi::kCompLinear;
    const bool mask_linear = linear && p.has_mask && mask.info().bpp != 1;
    Sampled ss, ms;
    if (p.has_src && !sampled(dev, c, c.temp[0], src, read_region(q, n, false), d, dr, ss)) return kCpuPath;
    if (p.has_mask && !sampled(dev, c, c.temp[1], mask, read_region(q, n, true), d, dr, ms)) return kCpuPath;
    Variant v;
    if (p.has_src) v.src = is_bytes24(src) ? Source::kBytes24 : Source::kTex;
    if (v.src == Source::kBytes24) v.linear = linear, v.src_bgr = src.info().swap_rb;
    if (p.has_mask) // 24-bit masks have no alpha and are dropped by the caller
        v.cover = mask.info().bpp == 1 ? Cover::kBits : Cover::kTex;
    Pass ps(dev, c, d, v, p.has_src || p.has_mask ? Layout::kRect : Layout::kPos, p.op);
    const double a = (p.color >> 24) / 255.0, scale = p.has_src || straight ? a / 255.0 : 1 / 255.0;
    for (uint32_t k = 0; k < 3; ++k) ps.cb[k] = f_le((p.color >> (16 - 8 * k) & 0xff) * scale);
    // solid colours of channels wider than 8 bits: the code the CPU packs, not the 8-bit value near it
    if (!p.has_src && !p.has_mask && !straight && d.info().r.bits > 8) {
        const uint32_t px = fmt2d_pack_rgb(d.fmt, p.color);
        for (int k = 0; k < 3; ++k) ps.cb[k] = f_le(fmt2d_unorm(d.fmt, px, k));
    }
    ps.cb[3] = f_le(a);
    if (p.has_src) {
        ps.cb[4] = f_le(1.0 / ss.tex.width), ps.cb[5] = f_le(1.0 / ss.tex.height), ps.cb[6] = f_le(straight ? 1 : 0);
        bind(c, 0, ss, linear && v.src == Source::kTex);
    }
    if (p.has_mask) {
        ps.cb[8] = f_le(1.0 / ms.tex.width), ps.cb[9] = f_le(1.0 / ms.tex.height);
        bind(c, 1, ms, mask_linear);
    }
    if (!ps.ready()) return kCpuPath;
    const double sbias = linear ? 0 : kPipeBias, mbias = mask_linear ? 0 : kPipeBias;
    for (size_t i = 0; i < n; ++i) {
        const Quad& r = q[i];
        uint32_t w[4][16] = {};
        for (uint32_t k = 0; k < 4; ++k) {
            uint32_t* o = w[0] + k * (ps.stride / 4);
            const bool right = k & 1, low = k & 2;
            o[0] = f_le(ps.ndc_x(r.x + (right ? r.w : 0))), o[1] = f_le(ps.ndc_y(r.y + (low ? r.h : 0)));
            if (ps.layout == Layout::kPos) continue;
            o[2] = f_le(edge(r.s[0], r.w, right, ss.x0, sbias)), o[3] = f_le(edge(r.s[1], r.h, low, ss.y0, sbias));
            put_bounds(o + 4, r.s, ss);
            o[8] = f_le(edge(r.m[0], r.w, right, ms.x0, mbias)), o[9] = f_le(edge(r.m[1], r.h, low, ms.y0, mbias));
            o[10] = f_le(r.s[0].du), o[11] = f_le(r.m[0].du);
            put_bounds(o + 12, r.m, ms);
        }
        if (!ps.rect(w[0])) return ps.failed();
    }
    return ps.flush() ? 0 : ps.failed();
}

uint32_t rgba_le(uint32_t argb) { // bytes R, G, B, A
    return abi::cpu_to_le32((argb & 0xff00ff00u) | (argb >> 16 & 0xff) | (argb & 0xff) << 16);
}

int32_t text_pipe(fb::FbDev* dev, const Surf& d, const Surf& atlas, bool background, const Glyph* g, size_t n,
                  const Region& dr, uint8_t writes = 0xf) {
    Context* cp = context(dev);
    if (!cp || !target_ok(dev, *cp, d)) return kCpuPath;
    Context& c = *cp;
    Region r;
    bool opaque = background;
    for (size_t i = 0; i < n; ++i) {
        if (!g[i].blank) r.add(g[i].ax, g[i].ay, g[i].ax + g[i].w, g[i].ay + g[i].h);
        opaque &= (g[i].blank || (g[i].fg >> 24) == 0xff) && (g[i].bg >> 24) == 0xff;
    }
    if (r.empty()) r.add(0, 0, 1, 1); // blank glyphs only
    Sampled as;
    if (!sampled(dev, c, c.temp[0], atlas, r, d, dr, as)) return kCpuPath;
    Variant v;
    v.src = Source::kText, v.cover = atlas.info().bpp == 1 ? Cover::kBits : Cover::kTex;
    Pass ps(dev, c, d, v, Layout::kText, opaque ? CompOp::kSrc : CompOp::kOver);
    c.st.blend[0].color_mask = writes;
    if (!(writes & 8) && d.info().bpp == 8) ps.v.out = Out::kRgba; // the colour's red instead of its alpha
    ps.cb[8] = f_le(1.0 / as.tex.width), ps.cb[9] = f_le(1.0 / as.tex.height);
    bind(c, 1, as, false);
    if (!ps.ready()) return kCpuPath;
    for (size_t i = 0; i < n; ++i) {
        const Glyph& e = g[i];
        uint32_t w[4][6];
        for (uint32_t k = 0; k < 4; ++k) {
            const uint32_t cx = k & 1 ? e.w : 0, cy = k & 2 ? e.h : 0;
            w[k][0] = f_le(ps.ndc_x(e.x + cx)), w[k][1] = f_le(ps.ndc_y(e.y + cy));
            w[k][2] = f_le(double(e.ax) + cx - as.x0), w[k][3] = f_le(double(e.ay) + cy - as.y0);
            w[k][4] = rgba_le(e.blank ? 0 : e.fg), w[k][5] = rgba_le(background ? e.bg : 0);
        }
        if (!ps.rect(w[0])) return ps.failed();
    }
    return ps.flush() ? 0 : ps.failed();
}

// ---- CPU path ----

// Heap copy of the pixels a command reads from memory it also writes.
struct Snapshot {
    Vec<uint8_t> data;
    bool take(sw2d::Surf& s, Region r) {
        const Fmt2dInfo& f = fmt2d(s.fmt);
        if (f.bpp == 1) r.x0 &= ~7u;
        const auto first = static_cast<uint32_t>(uint64_t{r.x0} * f.bpp / 8);
        const auto row = static_cast<uint32_t>(f.row_bytes(r.x1 - r.x0)), pitch = (row + 7) & ~7u;
        if (!data.resize(size_t{pitch} * (r.y1 - r.y0))) return false;
        sw2d::Surf to{data.data(), pitch, r.y1 - r.y0, pitch, Fmt2d::kA8}, from = s;
        from.fmt = Fmt2d::kA8; // bytes
        sw2d::copy(to, 0, 0, from, first, r.y0, row, r.y1 - r.y0);
        s.p = reinterpret_cast<volatile uint8_t*>(reinterpret_cast<uintptr_t>(data.data()) - uintptr_t{r.y0} * pitch - first);
        s.pitch = pitch;
        return true;
    }
    // The same of a tiled surface, through the driver's views
    bool take(fb::FbDev* dev, const Surf& t, const Region& r, sw2d::Surf& s) {
        const uint32_t b = t.info().bpp / 8, row = (r.x1 - r.x0) * b, pitch = (row + 7) & ~7u;
        if (!data.resize(size_t{pitch} * (r.y1 - r.y0)) || !tiled_rows(dev, t, r.rect(), data.data(), pitch)) return false;
        s = {reinterpret_cast<volatile uint8_t*>(reinterpret_cast<uintptr_t>(data.data()) - uintptr_t{r.y0} * pitch - uintptr_t{r.x0} * b),
             t.v.width, t.v.height, pitch, t.fmt};
        return true;
    }
};

// The format of the same layout whose alpha takes the place of padding bits.
Fmt2d with_alpha(Fmt2d f) {
    switch (f) {
    case Fmt2d::kXrgb1555: return Fmt2d::kArgb1555;
    case Fmt2d::kXrgb8888: return Fmt2d::kArgb8888;
    case Fmt2d::kXbgr8888: return Fmt2d::kAbgr8888;
    case Fmt2d::kXrgb2101010: return Fmt2d::kArgb2101010;
    default: return f;
    }
}

// Draws pixels of a CPU surface with the layout of d, padding bits included, at (x, y); src holds w x h pixels from (sx, sy).
int32_t send_pixels(fb::FbDev* dev, const Surf& d, uint32_t x, uint32_t y, uint32_t w, uint32_t h, const Surf& src,
                    uint32_t sx, uint32_t sy) {
    Surf to = d, from = src;
    to.fmt = from.fmt = with_alpha(d.v.fmt);
    Quad q;
    q.x = x, q.y = y, q.w = w, q.h = h;
    q.s[0] = {sx + 0.5, 1.0, static_cast<int32_t>(sx), static_cast<int32_t>(sx + w)};
    q.s[1] = {sy + 0.5, 1.0, static_cast<int32_t>(sy), static_cast<int32_t>(sy + h)};
    Paint p;
    p.has_src = true;
    const int32_t rc = composite_pipe(dev, to, p, from, {}, &q, 1, {x, y, x + w, y + h});
    return rc == kCpuPath ? abi::kErrNotImpl : rc;
}

// Source pixels for the CPU, copied when the command also writes them or when the driver has to show them.
bool cpu_source(fb::FbDev* dev, const Surf& s, const Region& r, const Surf& d, const Region& dr, Snapshot& keep, sw2d::Surf& out) {
    if (s.tiled()) return keep.take(dev, s, r, out);
    cpu_view(dev, s.v);
    out = s.cpu();
    return !overlaps(s, r, d, dr) || keep.take(out, r);
}

// Destination of a CPU path, a rectangle of a surface. Surfaces only the GPU can write are drawn in a heap copy that is
// sent back as a whole, tiled ones through a view.
class CpuTarget {
    fb::FbDev* dev_;
    const Surf& d_;
    Vec<uint8_t> copy_;
    ColorView tiles_;

public:
    Surf view;
    CpuTarget(fb::FbDev* dev, const Surf& d) : dev_(dev), d_(d), view(d) {}
    // Without keep the CPU writes all of r.
    bool begin(const Region& r, bool keep = true) {
        if (d_.tiled()) {
            if (!tiles_.open(dev_, d_.v.color, r.rect(), keep)) return false;
            view.v.in_vram = false, view.v.color = {}, view.v.cpu = tiles_.origin(), view.v.pitch = tiles_.pitch();
            return true;
        }
        cpu_view(dev_, d_.v);
        if (!host_only(dev_, d_.v)) return true;
        if (!copy_.resize(d_.v.size)) return false;
        view.v.in_vram = false, view.v.cpu = copy_.data();
        sw2d::copy(view.cpu(), 0, 0, d_.cpu(), 0, 0, d_.v.width, d_.v.height);
        return true;
    }
    // op(view, clip) over r: view is the surface as the CPU writes it, tiled ones in place piece by piece inside one tile
    // of the driver's views (color_pieces), clip the piece when r is cut, else null. Without keep the CPU writes all of r.
    template <class Op> int32_t run(const Region& r, bool keep, Op op) {
        if (!d_.tiled()) return !begin(r, keep) ? abi::kErrNoMem : op(view.cpu(), nullptr) ? finish(r) : abi::kErrNoMem;
        const pipe::Rect all = r.rect();
        int32_t rc = 0;
        color_pieces(dev_, d_.v.color, all, [&](const pipe::Rect& p) {
            if (!tiles_.open(dev_, d_.v.color, p, keep)) return rc = abi::kErrNoMem, false;
            view.v.in_vram = false, view.v.color = {}, view.v.cpu = tiles_.origin(), view.v.pitch = tiles_.pitch();
            const sw2d::Box clip{p.x, p.y, p.x + p.w, p.y + p.h};
            const bool whole = p.x == all.x && p.y == all.y && p.w == all.w && p.h == all.h;
            if (!op(view.cpu(), whole ? nullptr : &clip)) return (void)tiles_.close(false), rc = abi::kErrNoMem, false;
            return tiles_.close(true) || (rc = abi::kErrIo, false);
        });
        return rc;
    }
    int32_t finish(const Region& r) {
        if (d_.tiled()) return tiles_.close(true) ? 0 : abi::kErrIo;
        if (!host_only(dev_, d_.v)) {
            if (d_.v.in_vram && dev_->pipe_cpu_wrote) dev_->pipe_cpu_wrote(dev_, d_.v.vram, d_.v.size);
            return 0;
        }
        return send_pixels(dev_, d_, r.x0, r.y0, r.x1 - r.x0, r.y1 - r.y0, view, r.x0, r.y0);
    }
};

int32_t composite_cpu(fb::FbDev* dev, const Surf& d, const Paint& p, const Surf& src, const Surf& mask, const Quad* q,
                      size_t n, const Region& dr) {
    sw2d::Surf s, m;
    Snapshot sc, mc;
    // first the sources: only one view is open at a time
    if (p.has_src && !cpu_source(dev, src, read_region(q, n, false), d, dr, sc, s)) return abi::kErrNoMem;
    if (p.has_mask && !cpu_source(dev, mask, read_region(q, n, true), d, dr, mc, m)) return abi::kErrNoMem;
    CpuTarget t(dev, d);
    return t.run(dr, true, [&](const sw2d::Surf& v, const sw2d::Box* c) { return sw2d::composite(v, p, s, m, q, n, c); });
}

// ---- commands ----

bool surface(fb::FbDev* dev, FileId file, uint32_t handle, uint32_t fmt, Surf& s) {
    if (!bo_view(dev, handle, file, s.v) || s.v.fmt == Fmt2d::kNative) return false;
    s.fmt = s.v.fmt;
    if (fmt) {
        if (fmt >= static_cast<uint32_t>(Fmt2d::kCount)) return false;
        s.fmt = static_cast<Fmt2d>(fmt);
        if (s.info().bpp != fmt2d(s.v.fmt).bpp) return false;
    }
    if (s.tiled()) return true;
    return s.v.width && s.v.height && s.v.pitch >= s.info().row_bytes(s.v.width) &&
           uint64_t{s.v.pitch} * (s.v.height - 1) + s.info().row_bytes(s.v.width) <= s.v.size;
}

Surf native(const BoView& v) {
    Surf s;
    s.v = v, s.fmt = v.fmt;
    return s;
}

bool is_8888(const Surf& s) { return s.info().bpp == 32 && s.info().r.bits == 8; }

// Not in system pages that the GPU reaches behind it: only pipe operations know those
bool in_video_memory(const fb::FbDev* dev, const BoView& v) { return v.in_vram && (!dev->vram_bytes || v.vram < dev->vram_bytes); }

// The hooks of the screen's pixel size address surfaces by VRAM offset and pixel pitch; a host GPU takes any surface
// with the display's pitch for the front or back buffer.
bool hook_ok(const fb::FbDev* dev, const BoView& v) {
    const uint32_t b = v.bpp >= 8 ? v.bpp / 8 : 1;
    return in_video_memory(dev, v) && !(v.pitch % b) && (!dev->pipe_2d_host || host_only(dev, v) || v.pitch / b != dev->width);
}
bool screen_layout(const fb::FbDev* dev, const Surf& d) { return fmt2d_same_layout(d.fmt, dev->fmt); } // of the mono hook

fb::ColorSurf color_of(const Surf& s) {
    if (s.tiled()) return s.v.color;
    fb::ColorSurf c;
    c.vram_off = s.v.vram, c.fmt = s.info().pipe, c.width = s.v.width, c.height = s.v.height, c.pitch = s.v.pitch, c.bytes = s.v.size;
    return c;
}

// The driver's 2D engine, for operations on a tiled surface
bool engine_2d(fb::FbDev* dev, fb::ColorOp op, const Surf& d, const Surf* s = nullptr) {
    if (dev->hw_lost || !dev->color_2d || !d.v.in_vram || (s && !s->v.in_vram)) return false;
    const fb::ColorSurf dst = color_of(d), src = s ? color_of(*s) : fb::ColorSurf{};
    op.bytes = d.info().bytes(), op.dst = &dst, op.src = s ? &src : nullptr;
    return dev->color_2d(dev, op);
}

fb::ColorOp color_op(fb::ColorOpKind kind, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t pixel = 0, uint32_t back = 0) {
    fb::ColorOp op;
    op.kind = kind, op.x = x, op.y = y, op.w = w, op.h = h, op.pixel = pixel, op.back = back;
    return op;
}

bool hw_fill(fb::FbDev* dev, const Surf& d, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t px) {
    if (!d.v.in_vram) return false;
    if (d.tiled()) return engine_2d(dev, color_op(fb::ColorOpKind::kFill, x, y, w, h, px), d);
    const uint32_t bytes = d.info().bytes();
    if ((dev->fmt == Fmt2d::kXrgb8888 ? is_8888(d) && !(px >> 24) : d.info().bpp == dev->bpp) && dev->hw_fill_rect && hook_ok(dev, d.v) &&
        dev->hw_fill_rect(dev, static_cast<uint32_t>(d.v.vram), d.v.pitch / bytes, x, y, w, h, px))
        return true;
    if (!dev->hw_fill_area || !in_video_memory(dev, d.v)) return false;
    if (bytes == 3) // grey levels are equal bytes
        return (px & 0xff) == (px >> 8 & 0xff) && (px & 0xff) == px >> 16 &&
               dev->hw_fill_area(dev, {d.v.vram, d.v.pitch, x * 3, y}, w * 3, h, 1, px & 0xff);
    return dev->hw_fill_area(dev, {d.v.vram, d.v.pitch, x, y}, w, h, bytes, px);
}

// Bit copy between surfaces of one pixel size; source and destination may overlap.
bool hw_copy(fb::FbDev* dev, const Surf& d, const Surf& s, uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w,
             uint32_t h) {
    if (!d.v.in_vram || !s.v.in_vram) return false;
    if (d.tiled() || s.tiled()) {
        fb::ColorOp op = color_op(fb::ColorOpKind::kCopy, dx, dy, w, h);
        op.sx = sx, op.sy = sy;
        return engine_2d(dev, op, d, &s);
    }
    const uint32_t bytes = d.info().bytes();
    if (d.info().bpp == dev->bpp && d.v.pitch == s.v.pitch && dev->hw_blit_2d && hook_ok(dev, d.v) && hook_ok(dev, s.v) &&
        dev->hw_blit_2d(dev, static_cast<uint32_t>(d.v.vram), static_cast<uint32_t>(s.v.vram), d.v.pitch / bytes, dx, dy, sx,
                        sy, w, h))
        return true;
    if (!dev->hw_copy_area || !in_video_memory(dev, d.v) || !in_video_memory(dev, s.v)) return false;
    const uint32_t k = bytes == 3 ? 3 : 1;
    return dev->hw_copy_area(dev, {d.v.vram, d.v.pitch, dx * k, dy}, {s.v.vram, s.v.pitch, sx * k, sy}, w * k, h, bytes / k);
}

// Solid fills and plain copies through the driver's 2D hooks; n rectangles that do not read what they write.
bool composite_hooks(fb::FbDev* dev, const Surf& d, const Paint& p, const Surf& src, const Quad* q, size_t n) {
    if (p.op != CompOp::kSrc || p.has_mask || !d.v.in_vram || (p.flags & abi::kCompStraight)) return false;
    const Fmt2dInfo& f = d.info();
    const bool grey_alpha = !f.a.bits; // kFillRect clears alpha bits, only formats without them match
    if (!p.has_src) {
        if (!grey_alpha || !dev->hw_fill_rect) return false;
    } else if (p.color != 0xffffffffu || !src.v.in_vram || !fmt2d_same_layout(d.fmt, src.fmt) || (f.a.bits && !src.info().a.bits)) {
        return false;
    }
    for (size_t i = 0; i < n; ++i) {
        uint32_t sx, sy;
        if (p.has_src && !sw2d::inside(q[i], sx, sy)) return false;
    }
    for (size_t i = 0; i < n; ++i, ++q) {
        uint32_t sx = 0, sy = 0;
        if (p.has_src) {
            (void)sw2d::inside(*q, sx, sy);
            if (hw_copy(dev, d, src, q->x, q->y, sx, sy, q->w, q->h)) continue;
            if (!i) return false;
            wait_idle(dev);
            sw2d::copy(d.cpu(), q->x, q->y, src.cpu(), sx, sy, q->w, q->h);
        } else if (const uint32_t px = fmt2d_pack_rgb(d.fmt, p.color); !hw_fill(dev, d, q->x, q->y, q->w, q->h, px)) {
            if (!i) return false;
            wait_idle(dev);
            sw2d::fill(d.cpu(), q->x, q->y, q->w, q->h, px);
        }
    }
    return true;
}

// The same by the 2D engine if a surface is tiled, up to the first rectangle that it declines: how many it did
size_t composite_engine(fb::FbDev* dev, const Surf& d, const Paint& p, const Surf& src, const Quad* q, size_t n) {
    const Fmt2dInfo& f = d.info();
    if (p.op != CompOp::kSrc || p.has_mask || (p.flags & abi::kCompStraight)) return 0;
    if (p.has_src ? p.color != 0xffffffffu || !fmt2d_same_layout(d.fmt, src.fmt) || (f.a.bits && !src.info().a.bits)
                  : f.a.bits && !is_8888(d))
        return 0;
    const uint32_t px = fmt2d_pack_rgb(d.fmt, p.color) | (f.a.bits ? p.color & 0xff000000u : 0u);
    for (size_t i = 0; i < n; ++i) {
        uint32_t sx = 0, sy = 0;
        if (p.has_src ? !sw2d::inside(q[i], sx, sy) || !hw_copy(dev, d, src, q[i].x, q[i].y, sx, sy, q[i].w, q[i].h)
                      : !hw_fill(dev, d, q[i].x, q[i].y, q[i].w, q[i].h, px))
            return i;
    }
    return n;
}

// Runs a validated composition on the GPU or the CPU.
int32_t run_composite(fb::FbDev* dev, const Surf& d, Paint p, const Surf& src, const Surf& mask, const Quad* q, size_t n) {
    if (!n || p.op == CompOp::kDst) return 0;
    if (p.op == CompOp::kClear) p = Paint{CompOp::kSrc, 0, 0, false, false};
    if (p.has_mask && !mask.info().a.bits) p.has_mask = false;
    if (p.has_src && !src.info().a.bits) p.flags &= ~abi::kCompStraight;
    Region dr;
    for (size_t i = 0; i < n; ++i) dr.add(q[i].x, q[i].y, q[i].x + q[i].w, q[i].y + q[i].h);
    const bool tiled = d.tiled() || (p.has_src && src.tiled());
    // the hooks and the 2D engine copy one rectangle like memmove
    const auto in_turn = [&] { return !p.has_src || n == 1 || !overlaps(src, read_region(q, n, false), d, dr); };
    if (tiled && in_turn()) {
        const size_t done = composite_engine(dev, d, p, src, q, n);
        if (done == n) return ++g_2d_hw, 0;
        q += done, n -= done;
    }
    const int32_t r = composite_pipe(dev, d, p, src, mask, q, n, dr);
    if (r != kCpuPath) return ++g_2d_hw, r;
    if (!tiled && in_turn() && !host_only(dev, d.v) &&
        composite_hooks(dev, d, p, src, q, n))
        return ++g_2d_hw, 0;
    return ++g_2d_sw, composite_cpu(dev, d, p, src, mask, q, n, dr);
}

// Simple commands report a failure on tiled surfaces only; on others it is ignored as it always was.
int32_t tiled_rc(const Surf& d, int32_t rc) { return d.tiled() ? rc : 0; }

// keep_alpha: 32-bit surfaces get the alpha of the colour instead of 0
int32_t fill_fmt(fb::FbDev* dev, const Surf& d, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb, bool keep_alpha = false) {
    if (x >= d.v.width || y >= d.v.height || !w || !h || d.info().bpp < 8) return 0;
    w = w > d.v.width - x ? d.v.width - x : w, h = h > d.v.height - y ? d.v.height - y : h;
    const uint32_t a = keep_alpha && is_8888(d) ? rgb & 0xff000000u : 0u, px = fmt2d_pack_rgb(d.fmt, rgb) | a;
    if (hw_fill(dev, d, x, y, w, h, px)) return ++g_2d_hw, 0;
    Quad q;
    q.x = x, q.y = y, q.w = w, q.h = h;
    Paint p;
    // the packed colour, so the draw writes the bits of the CPU fill; alpha bits are cleared unless kept
    p.color = d.info().r.bits ? fmt2d_expand_rgb(d.fmt, px) | a : rgb << 24;
    const Region dr{x, y, x + w, y + h};
    const int32_t r = composite_pipe(dev, d, p, {}, {}, &q, 1, dr);
    if (r != kCpuPath) return ++g_2d_hw, tiled_rc(d, r);
    ++g_2d_sw;
    CpuTarget t(dev, d);
    return tiled_rc(d, t.run(dr, false, [&](const sw2d::Surf& v, const sw2d::Box* c) {
        const uint32_t x0 = c && c->x0 > x ? c->x0 : x, y0 = c && c->y0 > y ? c->y0 : y;
        const uint32_t x1 = c && c->x1 < x + w ? c->x1 : x + w, y1 = c && c->y1 < y + h ? c->y1 : y + h;
        if (x0 < x1 && y0 < y1) sw2d::fill(v, x0, y0, x1 - x0, y1 - y0, px);
        return true;
    }));
}

int32_t blit_fmt(fb::FbDev* dev, const Surf& d, const Surf& s, uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w,
                 uint32_t h) {
    if (dx >= d.v.width || dy >= d.v.height || sx >= s.v.width || sy >= s.v.height || !w || !h) return 0;
    auto lim = [](uint32_t& n, uint32_t at, uint32_t size) { n = n > size - at ? size - at : n; };
    lim(w, dx, d.v.width), lim(w, sx, s.v.width), lim(h, dy, d.v.height), lim(h, sy, s.v.height);
    if (d.info().bpp < 8 || s.info().bpp < 8) return 0;
    const Surf& any = d.tiled() ? d : s;
    const bool raw = fmt2d_same_layout(d.fmt, s.fmt);
    if (raw && hw_copy(dev, d, s, dx, dy, sx, sy, w, h)) return ++g_2d_hw, 0;
    Quad q;
    q.x = dx, q.y = dy, q.w = w, q.h = h;
    q.s[0] = {sx + 0.5, 1.0, static_cast<int32_t>(sx), static_cast<int32_t>(sx + w)};
    q.s[1] = {sy + 0.5, 1.0, static_cast<int32_t>(sy), static_cast<int32_t>(sy + h)};
    Surf from = s, to = d;
    if (raw) from.fmt = to.fmt = with_alpha(d.fmt); // padding bits travel with the colour
    Paint p;
    p.has_src = true;
    const Region dr{dx, dy, dx + w, dy + h}, sr{sx, sy, sx + w, sy + h};
    const bool memmove_ok = raw && d.v.pitch == s.v.pitch && d.v.vram == s.v.vram && d.v.cpu == s.v.cpu;
    const int32_t r = composite_pipe(dev, to, p, from, {}, &q, 1, dr);
    if (r != kCpuPath) return ++g_2d_hw, tiled_rc(any, r);
    ++g_2d_sw;
    if (raw && !any.tiled() && (memmove_ok || !overlaps(s, sr, d, dr)) && !host_only(dev, d.v)) {
        CpuTarget t(dev, d);
        if (!t.begin(dr)) return 0;
        cpu_view(dev, s.v);
        sw2d::copy(t.view.cpu(), dx, dy, s.cpu(), sx, sy, w, h);
        (void)t.finish(dr);
        return 0;
    }
    return tiled_rc(any, composite_cpu(dev, to, p, from, {}, &q, 1, dr));
}

// Opaque 1 bpp glyphs through the driver's mono hook, adjacent ones in one call, others on the CPU. On tiled surfaces
// the 2D engine takes them, up to the first that it declines. How many are done.
size_t text_mono_hook(fb::FbDev* dev, const Surf& d, const Surf& atlas, const Glyph* g, size_t n) {
    if (atlas.info().bpp != 1) return 0;
    if (d.tiled() ? !dev->color_2d || (d.info().a.bits && !is_8888(d)) : !dev->hw_blit_mono1bpp || !screen_layout(dev, d) || !hook_ok(dev, d.v))
        return 0;
    if (atlas.v.in_vram) cpu_view(dev, atlas.v);
    constexpr uint32_t kMaxWidth = 512; // pixels per call, within the limits of every driver
    auto fits = [](const Glyph& e) {
        return !((e.w | (e.blank ? 0 : e.ax)) & 7) && (e.blank || (e.fg >> 24) == 0xff) && (e.bg >> 24) == 0xff;
    };
    Vec<uint8_t> bits;
    for (size_t i = 0, k; i < n; i = k) {
        Glyph run = g[i];
        bool ok = fits(run);
        for (k = i + 1; ok && k < n; ++k) {
            const Glyph& e = g[k];
            if (!fits(e) || e.y != run.y || e.h != run.h || e.x != run.x + run.w || e.bg != run.bg ||
                (!e.blank && !run.blank && e.fg != run.fg) || run.w + e.w > kMaxWidth)
                break;
            if (!e.blank && run.blank) run.fg = e.fg, run.blank = false;
            run.w += e.w;
        }
        const uint32_t row = run.w / 8;
        if (ok && (ok = bits.resize(size_t{row} * run.h))) {
            uint8_t* out = bits.data();
            for (size_t j = i; j < k; out += g[j].w / 8, ++j)
                for (uint32_t y = 0; y < run.h; ++y)
                    for (uint32_t b = 0; b < g[j].w / 8; ++b)
                        out[size_t{y} * row + b] =
                            g[j].blank ? 0 : atlas.v.cpu[size_t{g[j].ay + y} * atlas.v.pitch + g[j].ax / 8 + b];
            if (d.tiled()) {
                const uint32_t a = d.info().a.bits ? 0xff000000u : 0u;
                fb::ColorOp op = color_op(fb::ColorOpKind::kMono, run.x, run.y, run.w, run.h, fmt2d_pack_rgb(d.fmt, run.fg) | a,
                                          fmt2d_pack_rgb(d.fmt, run.bg) | a);
                op.bits = bits.data(), op.bits_len = bits.size();
                ok = engine_2d(dev, op, d);
            } else {
                ok = dev->hw_blit_mono1bpp(dev, static_cast<uint32_t>(d.v.vram), d.v.pitch / d.info().bytes(), run.x, run.y, run.w,
                                           run.h, fmt2d_pack_rgb(dev->fmt, run.fg), fmt2d_pack_rgb(dev->fmt, run.bg), bits.data(), bits.size());
            }
        }
        if (ok) continue;
        if (d.tiled()) return i;
        cpu_view(dev, d.v);
        sw2d::text(d.cpu(), atlas.cpu(), true, g + i, k - i);
    }
    return n;
}

int32_t run_text(fb::FbDev* dev, const Surf& d, const Surf& atlas, bool background, const Glyph* g, size_t n) {
    if (!n) return 0;
    Region dr, ar;
    for (size_t i = 0; i < n; ++i) {
        dr.add(g[i].x, g[i].y, g[i].x + g[i].w, g[i].y + g[i].h);
        if (!g[i].blank) ar.add(g[i].ax, g[i].ay, g[i].ax + g[i].w, g[i].ay + g[i].h);
    }
    if (overlaps(atlas, ar, d, dr)) return abi::kErrInval;
    if (d.tiled() && background) {
        const size_t done = text_mono_hook(dev, d, atlas, g, n);
        if (done == n) return ++g_2d_hw, 0;
        g += done, n -= done;
    }
    const int32_t r = text_pipe(dev, d, atlas, background, g, n, dr);
    if (r != kCpuPath) return ++g_2d_hw, r;
    if (!d.tiled() && background && !d.info().a.bits && text_mono_hook(dev, d, atlas, g, n)) return ++g_2d_hw, 0;
    ++g_2d_sw;
    sw2d::Surf from = atlas.cpu();
    Snapshot glyphs;
    if (!ar.empty() && !cpu_source(dev, atlas, ar, d, dr, glyphs, from)) return abi::kErrNoMem;
    CpuTarget t(dev, d);
    return t.run(dr, true, [&](const sw2d::Surf& v, const sw2d::Box* c) { return sw2d::text(v, from, background, g, n, c), true; });
}

int32_t mono_1bpp(fb::FbDev* dev, const Surf& d, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t fg, uint32_t bg,
               const uint8_t* bits, uint64_t len) {
    if (!w || !h || (w & 7) || x > d.v.width || w > d.v.width - x || y > d.v.height || h > d.v.height - y ||
        d.info().bpp < 8 || uint64_t{w / 8} * h > len)
        return 0;
    if (d.tiled()) {
        fb::ColorOp op = color_op(fb::ColorOpKind::kMono, x, y, w, h, fmt2d_pack_rgb(d.fmt, fg), fmt2d_pack_rgb(d.fmt, bg));
        op.bits = bits, op.bits_len = static_cast<size_t>(len);
        if (engine_2d(dev, op, d)) return ++g_2d_hw, 0;
    } else if (screen_layout(dev, d) && dev->hw_blit_mono1bpp && hook_ok(dev, d.v) &&
        dev->hw_blit_mono1bpp(dev, static_cast<uint32_t>(d.v.vram), d.v.pitch / d.info().bytes(), x, y, w, h,
                              fmt2d_pack_rgb(dev->fmt, fg), fmt2d_pack_rgb(dev->fmt, bg), bits,
                              static_cast<size_t>(len))) {
        return ++g_2d_hw, 0;
    }
    // draws write the bits of the CPU path (fill_fmt)
    if (d.info().r.bits) fg = fmt2d_expand_rgb(d.fmt, fmt2d_pack_rgb(d.fmt, fg)), bg = fmt2d_expand_rgb(d.fmt, fmt2d_pack_rgb(d.fmt, bg));
    // one glyph of a system memory atlas; destination alpha bits are cleared like kFillRect does
    Surf a;
    a.v.cpu = const_cast<uint8_t*>(bits), a.v.size = len, a.v.width = w, a.v.height = h, a.v.pitch = w / 8;
    a.fmt = Fmt2d::kA1;
    Surf to = d;
    Glyph g;
    g.x = x, g.y = y, g.w = w, g.h = h, g.fg = fg | 0xff000000u, g.bg = bg | 0xff000000u;
    if (!d.info().a.bits) return tiled_rc(d, run_text(dev, to, a, true, &g, 1));
    const Region dr{x, y, x + w, y + h};
    bool ok = true;
    if (d.info().bpp > 8) { // the background clears alpha, the glyph draw keeps it
        Quad q;
        q.x = x, q.y = y, q.w = w, q.h = h;
        Paint p;
        p.color = bg & 0xffffffu;
        ok = composite_pipe(dev, d, p, {}, {}, &q, 1, dr) == 0;
    } else { // kA8 takes the low byte
        g.fg = 0xff000000u | (fg & 0xff) << 16, g.bg = 0xff000000u | (bg & 0xff) << 16;
    }
    if (ok && text_pipe(dev, d, a, true, &g, 1, dr, 0x7) == 0) return ++g_2d_hw, 0;
    ++g_2d_sw;
    CpuTarget t(dev, d);
    const uint32_t f = fmt2d_pack_rgb(d.fmt, fg), b = fmt2d_pack_rgb(d.fmt, bg);
    return tiled_rc(d, t.run(dr, false, [&](const sw2d::Surf& s, const sw2d::Box* c) {
        const uint32_t r0 = c && c->y0 > y ? c->y0 - y : 0, r1 = c && c->y1 < y + h ? c->y1 - y : h;
        const uint32_t i0 = c && c->x0 > x ? c->x0 - x : 0, i1 = c && c->x1 < x + w ? c->x1 - x : w;
        for (uint32_t r = r0; r < r1; ++r)
            for (uint32_t i = i0; i < i1; ++i)
                sw2d::fill(s, x + i, y + r, 1, 1, bits[size_t{r} * (w / 8) + i / 8] >> (7 - i % 8) & 1 ? f : b);
        return true;
    }));
}

struct Args {
    const uint8_t* p;
    uint32_t operator[](uint32_t i) const { return abi::rd_le32(p + size_t{i} * 4); }
    int32_t i(uint32_t k) const { return static_cast<int32_t>((*this)[k]); }
};

Clip clip_to(const Surf& d, int32_t x, int32_t y, uint32_t w, uint32_t h) {
    Clip c{x < 0 ? 0 : x, y < 0 ? 0 : y, int64_t{x} + w, int64_t{y} + h};
    if (c.x1 > d.v.width) c.x1 = d.v.width;
    if (c.y1 > d.v.height) c.y1 = d.v.height;
    return c;
}

// Destination span [a, a + n) inside [c0, c1); false when nothing is left.
bool clip_span(int64_t a, int64_t n, int64_t c0, int64_t c1, uint32_t& at, uint32_t& len) {
    const int64_t lo = a < c0 ? c0 : a, hi = a + n > c1 ? c1 : a + n;
    if (lo >= hi) return false;
    at = static_cast<uint32_t>(lo), len = static_cast<uint32_t>(hi - lo);
    return true;
}

// Maps destination pixels from `at` on to the source span [s, s + sn) of a surface `size` pixels wide.
bool map_axis(int64_t d, int64_t dn, uint32_t at, int64_t s, int64_t sn, uint32_t size, Axis& a) {
    const int64_t lo = sn < 0 ? s + sn : s, hi = sn < 0 ? s : s + sn;
    if (hi <= 0 || lo >= size || lo >= hi) return false;
    a.lo = static_cast<int32_t>(lo < 0 ? 0 : lo), a.hi = static_cast<int32_t>(hi > size ? size : hi);
    a.du = static_cast<double>(sn) / static_cast<double>(dn);
    // whole pixels first: unscaled positions stay exact at any offset
    const int64_t k = at - d;
    a.u0 = static_cast<double>(s) + (static_cast<double>(2 * k + 1) * static_cast<double>(sn)) / (2.0 * static_cast<double>(dn));
    return true;
}

int32_t cmd_composite(fb::FbDev* dev, FileId file, const Args& a, uint32_t words) {
    if (words < abi::kCompositeWords) return abi::kErrInval;
    const bool has_src = a[2] != kPipeNone, has_mask = a[3] != kPipeNone;
    const uint32_t op = a[4], flags = a[5], fmts = a[6], per = abi::comp_rect_words(has_src, has_mask);
    if (op >= static_cast<uint32_t>(CompOp::kCount) || (flags & ~(abi::kCompStraight | abi::kCompLinear)) || fmts >> 24 ||
        (words - abi::kCompositeWords) % per)
        return abi::kErrInval;
    Surf d, s, m;
    if (!surface(dev, file, a[1], fmts & 0xff, d) || d.info().bpp < 8 ||
        (has_src && (!surface(dev, file, a[2], fmts >> 8 & 0xff, s) || s.info().bpp < 8)) ||
        (has_mask && !surface(dev, file, a[3], fmts >> 16 & 0xff, m)))
        return abi::kErrInval;
    const Clip c = clip_to(d, a.i(8), a.i(9), a[10], a[11]);
    const uint32_t n = (words - abi::kCompositeWords) / per;
    Vec<Quad> quads;
    if (!quads.reserve(n)) return abi::kErrNoMem;
    for (uint32_t k = 0; k < n; ++k) {
        uint32_t w = abi::kCompositeWords + k * per;
        const int32_t dx = a.i(w), dy = a.i(w + 1), dw = a.i(w + 2), dh = a.i(w + 3);
        Quad q;
        if (!clip_span(dx, dw, c.x0, c.x1, q.x, q.w) || !clip_span(dy, dh, c.y0, c.y1, q.y, q.h)) continue;
        bool ok = true;
        auto axes = [&](Axis* ax, const Surf& t) {
            w += 4;
            ok = ok && map_axis(dx, dw, q.x, a.i(w), a.i(w + 2), t.v.width, ax[0]) &&
                 map_axis(dy, dh, q.y, a.i(w + 1), a.i(w + 3), t.v.height, ax[1]);
        };
        if (has_src) axes(q.s, s);
        if (has_mask) axes(q.m, m);
        if (ok) (void)quads.push(q);
    }
    Paint p;
    p.op = static_cast<CompOp>(op), p.flags = flags, p.color = a[7], p.has_src = has_src, p.has_mask = has_mask;
    return run_composite(dev, d, p, s, m, quads.data(), quads.size());
}

int32_t cmd_text(fb::FbDev* dev, FileId file, const Args& a, uint32_t words) {
    if (words < abi::kTextWords) return abi::kErrInval;
    const uint32_t flags = a[3], fmts = a[4], cw = a[9] & 0xffff, ch = a[9] >> 16;
    const bool cells = flags & abi::kTextCells, background = flags & abi::kTextBackground;
    Surf d, at;
    if ((flags & ~(abi::kTextBackground | abi::kTextCells)) || fmts >> 16 || !surface(dev, file, a[1], fmts & 0xff, d) ||
        d.info().bpp < 8 || !surface(dev, file, a[2], fmts >> 8, at) || !at.info().a.bits)
        return abi::kErrInval;
    const uint32_t cols = cells && cw ? at.v.width / cw : 0, rows = cells && ch ? at.v.height / ch : 0;
    if (cells && (!cols || !rows)) return abi::kErrInval;
    const Clip c = clip_to(d, a.i(5), a.i(6), a[7], a[8]);
    auto lo16 = [](uint32_t v) { return static_cast<int32_t>(static_cast<int16_t>(v & 0xffff)); };
    auto hi16 = [](uint32_t v) { return static_cast<int32_t>(static_cast<int16_t>(v >> 16)); };
    Vec<Glyph> list;
    auto add = [&](int64_t x, int64_t y, uint32_t ax, uint32_t ay, uint32_t w, uint32_t h, uint32_t fg, uint32_t bg, bool blank) {
        Glyph g;
        if ((blank && !background) || !clip_span(x, w, c.x0, c.x1, g.x, g.w) || !clip_span(y, h, c.y0, c.y1, g.y, g.h))
            return true;
        g.fg = fg, g.bg = bg, g.blank = blank;
        if (!blank) g.ax = ax + static_cast<uint32_t>(g.x - x), g.ay = ay + static_cast<uint32_t>(g.y - y);
        return list.push(g);
    };
    for (uint32_t w = abi::kTextWords; w < words;) {
        if (words - w < abi::kTextRunWords) return abi::kErrInval;
        const int32_t x = lo16(a[w]), y = hi16(a[w]);
        const uint32_t n = a[w + 1], fg = a[w + 2], bg = a[w + 3];
        w += abi::kTextRunWords;
        if (cells ? n > 2 * uint64_t{words - w} : n > (words - w) / 3) return abi::kErrInval;
        for (uint32_t k = 0; k < n; ++k) {
            bool ok;
            if (cells) {
                const uint32_t cell = a[w + k / 2] >> (k & 1 ? 16 : 0) & 0xffff;
                ok = add(x + int64_t{k} * cw, y, cell % cols * cw, cell / cols * ch, cw, ch, fg, bg, cell / cols >= rows);
            } else {
                const uint32_t pos = a[w + 3 * k], src = a[w + 3 * k + 1], size = a[w + 3 * k + 2];
                const uint32_t ax = src & 0xffff, ay = src >> 16, gw = size & 0xffff, gh = size >> 16;
                if (ax + gw > at.v.width || ay + gh > at.v.height) return abi::kErrInval;
                ok = add(int64_t{x} + lo16(pos), int64_t{y} + hi16(pos), ax, ay, gw, gh, fg, bg, false);
            }
            if (!ok) return abi::kErrNoMem;
        }
        w += cells ? (n + 1) / 2 : 3 * n;
    }
    return run_text(dev, d, at, background, list.data(), list.size());
}

} // namespace

int32_t clear_2d(fb::FbDev* dev, const BoView& d, uint32_t argb) {
    return d.fmt == Fmt2d::kNative ? 0 : fill_fmt(dev, native(d), 0, 0, d.width, d.height, argb, true);
}

int32_t fill_2d(fb::FbDev* dev, const BoView& d, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    return d.fmt == Fmt2d::kNative ? 0 : fill_fmt(dev, native(d), x, y, w, h, rgb);
}

int32_t blit_2d(fb::FbDev* dev, const BoView& d, const BoView& s, uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy,
                uint32_t w, uint32_t h) {
    return d.fmt == Fmt2d::kNative || s.fmt == Fmt2d::kNative ? 0 : blit_fmt(dev, native(d), native(s), dx, dy, sx, sy, w, h);
}

bool host_write_2d(fb::FbDev* dev, const BoView& d, uint32_t x, uint32_t y, uint32_t w, uint32_t h, const uint8_t* rows,
                   uint32_t pitch, int32_t& rc) {
    if (!host_only(dev, d) && !d.tiled()) return false;
    Surf src = native(d);
    src.v.in_vram = false, src.v.color = {}, src.v.cpu = const_cast<uint8_t*>(rows), src.v.size = uint64_t{pitch} * h;
    src.v.width = w, src.v.height = h, src.v.pitch = pitch;
    rc = send_pixels(dev, native(d), x, y, w, h, src, 0, 0);
    return true;
}

int32_t exec_2d(fb::FbDev* dev, FileId file, const uint8_t* cmd, uint32_t words) {
    const Args a{cmd};
    Surf d, s;
    switch (abi::gpu_cmd_op(a[0])) {
    case GpuCmdOp::kComposite: return cmd_composite(dev, file, a, words);
    case GpuCmdOp::kText: return cmd_text(dev, file, a, words);
    case GpuCmdOp::kFillRect:
        return words >= 7 && surface(dev, file, a[1], 0, d) ? fill_fmt(dev, d, a[2], a[3], a[4], a[5], a[6]) : 0;
    case GpuCmdOp::kBlit2d:
        if (words >= 9 && surface(dev, file, a[1], 0, d) && surface(dev, file, a[2], 0, s))
            return blit_fmt(dev, d, s, a[3], a[4], a[5], a[6], a[7], a[8]);
        return 0;
    case GpuCmdOp::kBlitMono1bpp:
        if (words >= 8 && surface(dev, file, a[1], 0, d))
            return mono_1bpp(dev, d, a[2], a[3], a[4], a[5], a[6], a[7], cmd + 32, uint64_t{words - 8} * 4);
        return 0;
    default: return abi::kErrInval;
    }
}

} // namespace gpusrv
