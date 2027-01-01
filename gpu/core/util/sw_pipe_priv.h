// Internal shared definitions for the software programmable pipeline
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/mem.h"
#include "core/shader/fmath.h"
#include "core/shader/interp.h"
#include "core/util/geom_rules.h"
#include "core/util/sw_fmt.h"
#include "core/util/sw_mem.h"
#include "core/util/sw_pipe.h"
#include "core/util/sw_tess.h"
#include "core/util/sw_tex.h"

namespace gpu::sw {

struct Shader {
    shader::interp::Program* prog;
};

namespace detail {

namespace fm = gpu::fmath;
namespace ip = gpu::shader::interp;
namespace gr = gpu::geom_rules;
using abi::PipeBlendEq;
using abi::PipeBlendFactor;
using abi::PipeCompare;
using abi::PipePolyMode;
using abi::PipePrim;
using abi::PipeStencilOp;
using shader::Interp;
using shader::Sem;

// Window coordinates are snapped to 1/256 pixel; the guard band keeps x/y clipping rare and
// all edge function products below 2^53.
constexpr int32_t kSubBits = gr::kSubBits, kSub = gr::kSub, kHalf = kSub / 2;
constexpr float kGuard = 65536.0f, kCoordClamp = 131072.0f, kMaxWide = 4096.0f;
constexpr float kWMin = 1e-30f;
constexpr int32_t kMaxDim = 16384;
constexpr uint32_t kBatch = 1024, kHistory = 10, kHashBits = 11;
constexpr uint32_t kCarry = 3 + kHistory + shader::kMaxPatchVertices;
constexpr uint32_t kGsRing = 4, kGsBase = 2 * kCarry + kBatch; // slots of the last vertices a geometry shader emitted
constexpr uint32_t kTessBase = kGsBase + kGsRing; // then the vertices of the domain points of a patch
constexpr uint32_t kNone = 0xffffffffu;
constexpr uint64_t kCodeKilled = 1ull << 63;
constexpr uint32_t kPlaneW = 6, kPlaneUser = 8;

inline float f(uint32_t u) { return fm::from_bits(u); }
inline uint32_t u(float v) { return fm::bits(v); }

struct Vtx {
    float clip[4];
    float win[4]; // window x, y, z and 1/w (valid when w > 0)
    uint64_t code;
    float psize;
    uint32_t edge; // kPipeSetEdgeFlags: the edge from this vertex is a boundary edge
    uint32_t layer, view;
};
static_assert(sizeof(Vtx) == 56);
constexpr uint32_t kHdr = sizeof(Vtx) / 4;
inline float* attr(Vtx* v) { return reinterpret_cast<float*>(v + 1); }
inline const float* attr(const Vtx* v) { return reinterpret_cast<const float*>(v + 1); }

struct Rect32 {
    int32_t x0, y0, x1, y1; // exclusive x1 / y1
};

enum : uint8_t { kInFetch, kInConst, kInVertexId, kInInstanceId };
struct VsIn {
    uint32_t reg;
    uint8_t kind;
    PipeFmt fmt;
    const uint8_t* base;
    uint64_t size;
    uint32_t offset, stride, divisor;
    uint32_t value[4];
};

enum : uint8_t { kOutPos, kOutPsize, kOutLayer, kOutView, kOutAttr, kOutVec };
struct VsOut {
    uint32_t reg;
    uint8_t kind;
    uint32_t dst[4]; // attribute offsets per component (kNone = unused)
};

enum : uint8_t { kFsVary, kFsFlat, kFsFragCoord, kFsFrontFace, kFsPointCoord, kFsPrimId, kFsLayer, kFsView, kFsSamplePos, kFsHelper, kFsConst,
                 kFsLineAa }; // kFsLineAa: line coverage geometry of a raster batch (prim_aa.h kLineVarying)
struct FsIn {
    uint32_t reg;
    uint8_t kind;
    bool np;      // noperspective
    uint32_t off, off_back;
    uint32_t plane = 0; // of Ctx::planes
};

enum : uint8_t { kPrimTri, kPrimLine, kPrimPoint };
struct Tri {
    int32_t X[3], Y[3];
    float z[3], q[3];
    const float* a[3];
    const float* flat;
    bool front;
    uint8_t kind;
    float offset;
    float px, py, psize;
    const Rect32* rect;
    float lx, ly;       // line start (window) and stipple counter there
    float ldx, ldy;     // line end minus start
    uint32_t lcount;
    int32_t lfirst, lstep; // aliased lines: the major axis pixel of counter lcount, the direction
    bool ymajor;
    bool lmajor = false; // line_t by the major axis coordinate (Raster::line_major)
    bool lback = false;  // ends a subpixel back, ties by the top-left rule (Raster::line_back)
    bool aa = false;    // antialiased line or point: coverage from the line rectangle or the point circle
    bool round = false; // multisampled round point: the samples inside its circle
    float ux, uy, len, lh, lstip; // unit direction, length, half width, stipple distance at the start
};

struct Rt;
// Writes the pixels `mask` of a quad at px, its rows `pitch` bytes apart
using RtFn = void (*)(const Rt& rt, uint8_t* px, uint32_t pitch, const ip::Reg& col, const ip::Reg& src1, uint32_t mask);
// Batched writer for n quads (1..4) of a Frags group, hoisting blend/format constants once.
using RtGroupFn = void (*)(const Rt& rt, const int32_t* xs, const int32_t* ys, const ip::Reg* cols, const ip::Reg* src1s, uint32_t live, uint32_t n);
// Native JIT 4-lane perspective varying interpolation across n quad groups (1..4).
struct InterpArgs {
    const float* b1;       // [n][4]
    const float* b2;       // [n][4]
    float* wi;             // [n][4] output 1/w
    const float* planes;   // [n_varyings * 4 * 3]
    ip::Reg** dst_regs;    // [n_varyings] pointers to fsm.in(reg)
    float q0, q1, q2;
    uint32_t n;
};
using InterpFn = void (*)(const InterpArgs* args);
struct Rt {
    uint8_t *base, *base0; // of the layer drawn to, of the first
    uint64_t layer_stride;
    uint32_t pitch, bpp, out;
    RtFn quad;
    RtGroupFn group;
    pipe::Blend blend;
    float bc[4];
    bool full;
    uint8_t wmask[16];
    RtFn store; // logic op: packs the fragment colour before combining it with the framebuffer bits
};

// Offset of the stencil in a texel
inline uint32_t stencil_byte(PipeFmt f) { return f == PipeFmt::kZ32FloatS8X24Uint ? 4u : 3u; }

struct Ds;
using DsFn = uint32_t (*)(const Ds& ds, int32_t qx, int32_t qy, const float z[4], uint32_t mask, bool front);
struct DsPlane {
    uint8_t *base, *base0;
    uint64_t layer_stride;
    uint32_t pitch, bpp;
    uint8_t* at(int32_t x, int32_t y) const { return base + uint64_t(y) * pitch + uint64_t(x) * bpp; }
};
struct Ds {
    DsPlane z, separate;
    bool test, write, stencil, bounds;
    PipeCompare zfunc;
    float zmin, zmax;
    pipe::Stencil face[2]; // front, back
    DsFn quad;
    const pipe::DepthCodec* codec = nullptr; // depth words of a driver's encoding
};

// Shared fragment / surface helpers (defined in sw_pipe_rast.cc)
void rt_logic(const Rt& rt, uint8_t* px, uint32_t pitch, const ip::Reg& col, const ip::Reg& src1, uint32_t mask);
bool select_rt(PipeFmt fmt, bool blend, RtFn& fn, bool& unorm);
DsFn select_ds(PipeFmt fmt, bool stencil = true);
uint32_t ds_codec_quad(const Ds& ds, int32_t qx, int32_t qy, const float z[4], uint32_t mask, bool front);
bool surface_extent(const pipe::Surface& s, uint64_t vram_size, uint32_t bpp, int32_t& w, int32_t& h);

struct HashEnt {
    uint32_t key, slot, gen;
};

// Quads of one primitive that wait for shading: no two cover the same pixel, so they run together
struct Frags {
    uint32_t n = 0, mask = 0; // quads, lanes to shade
    int32_t x[ip::kGroups], y[ip::kGroups];
    alignas(16) float b1[ip::kGroups][4], b2[ip::kGroups][4], z[ip::kGroups][4], aa[ip::kGroups][4];
};

struct Setup {
    // depth at the pixel (zx0, zy0) and its steps, in double: barycentrics from far vertices cancel in float
    double z0, zdx, zdy;
    int32_t zx0, zy0;
    float q0, q1, q2;
    float b1x, b1y, b2x, b2y; // barycentric steps of a pixel
    bool zclamp;              // offset depth, clamped to [0, 1] (GL 4.6 section 14.6.5)
};

// Viewport transform, guard band planes in NDC and render areas of one viewport index
struct View {
    bool on = false;
    float sx = 0, cx = 0, sy = 0, cy = 0, sz = 0, cz = 0, gxlo = 0, gxhi = 0, gylo = 0, gyhi = 0, zlo = 0, zhi = 1;
    Rect32 tri{}, line{}, point{};
};

struct Ctx {
    RasterBatch* batch = nullptr;
    GeomBatch* geom = nullptr;
    bool bias_hw = false; // raster batch: the caller's rasterizer applies the fill offset
    void (*progress)() = nullptr;
    uint32_t raster_pixels = 0;
    bool batch_failed = false;
    uint32_t geom_off[32]{};
    uint8_t* vram = nullptr;
    uint64_t vram_size = 0;
    const pipe::State* st = nullptr;
    pipe::Draw draw;

    ip::Program *vsp = nullptr, *fsp = nullptr, *gsp = nullptr, *own_vs = nullptr, *own_fs = nullptr, *own_gs = nullptr;
    ip::Program *tcp = nullptr, *tep = nullptr, *own_tc = nullptr, *own_te = nullptr;
    ip::Program* lastp = nullptr; // the stage before the rasterizer
    ip::Machine vm, fsm, gm, tcm, tem;

    // Tessellation: the VS output of every control shader input (vertices hold them), then per patch
    struct Link {
        uint32_t in, out; // evaluation shader input, control shader output (kNone: not written)
        bool patch;
    };
    Vec<uint32_t> tins, pmem;
    Vec<Link> tlink;
    Vec<ip::Machine::Context*> tctx; // invocation groups waiting at a barrier
    tess::Patch tess;
    int32_t patch[shader::kMaxPatchVertices]; // vertices of the open patch
    // Geometry shader: the output of the stage before for every input (vertices hold the inputs), the open output primitive
    Vec<uint32_t> gins;
    uint32_t gprim_in = kNone, ginv_in = kNone, gcount = 0, gn = 0, gnext = 0;
    int32_t ga = -1, gb = -1;
    bool in_gs = false;
    uint32_t prim_id = 0, layers = 1, cur_layer = 0;
    int32_t hist[kHistory]; // last vertices of primitives with adjacency, the latest at an - 1
    pipe::PrimCount* prims = nullptr;
    uint64_t* fs_count = nullptr; // fragment shader invocations, of every sample pass
    void stat(abi::PipeQueryType t, uint64_t n = 1) {
        if (prims) prims->stat(t) += n;
    }
    void prim_done(uint32_t n = 1) { prim_id += n, stat(abi::PipeQueryType::kIaPrims, n); }
    TexStage* tex[pipe::kStages] = {};
    StageMem mem[pipe::kStages];

    Vec<VsIn> vins;
    Vec<VsOut> vouts;
    Vec<FsIn> fins;
    uint32_t nattr = 0, n_lin = 0, n_np = 0, n_flat = 0, cd_off = 0, ncd = 0, vstride = 0, nplanes_fs = 0;
    uint32_t cull_mask = 0, ncull = 0; // written cull distances of the last stage, attributes after the clip distances
    uint32_t depth_out = kNone;
    bool need_w = false, varying = false; // the fragment program reads 1/w; or the primitive has inputs that vary
    bool fs_all = false; // the lanes of a quad run together
    bool fs_pass = false; // the outputs are inputs as they are
    InterpFn interp_fn = nullptr;
    InterpFn interp_fn_affine = nullptr;
    uint32_t interp_nv = 0;
    uint32_t interp_reg[32] = {};
    bool has_special_fins = false; // kFsFragCoord / kFsHelper / kFsPointCoord present in fins
    bool ds_clamped_01 = false;    // ds.quad already clamps z to [0, 1]
    uint64_t draw_gen = 0;         // unique per draw for SMP worker reuse
    // Fragment program output of a shaded quad
    ip::Reg& fs_out(uint32_t o, uint32_t g) { return fs_pass ? *fsm.in(ip::pass_input(fsp, o), 0, g) : *fsm.out(o, g); }
    ip::Reg& fs_out_w(ip::Machine& wf, uint32_t o, uint32_t g) const {
        return fs_pass ? *wf.in(ip::pass_input(fsp, o), 0, g) : *wf.out(o, g);
    }

    // Stream output: captured words of a vertex follow its attributes, in the order of the declarations
    struct Capture {
        uint32_t reg; // vertex program output, kNone: not written
        pipe::StreamDecl d;
    };
    Vec<Capture> caps;
    uint32_t cap_off = 0, so_verts[shader::kMaxVertexStreams] = {}; // vertices written so far
    bool so_full[shader::kMaxVertexStreams] = {}, raster_on = false;

    Vec<float> vbuf, scratch, planes;
    uint32_t scratch_used = 0, scratch_cap = 0;
    Vec<int32_t> eslot;
    Vec<HashEnt> hash;
    uint32_t gen = 0;
    Vec<Vtx*> poly[2], vpoly[2]; // clipped to the guard band, then to the view volume for polygon modes line and point
    Vec<uint8_t> pflag[2], vflag[2];
    Vec<int32_t> snap;
    Vec<float> lcorner; // inputs at the four corners of a line, n_np each
    Vec<float> pbuf;    // the vertices of the open polygon primitive
    Vec<Vtx*> pvtx;
    Vec<uint8_t> pedge;
    uint32_t pcount = 0;

    Rt rt[pipe::kMaxTargets];
    uint32_t nrt = 0;
    Ds ds{};
    bool ds_on = false, early = false;
    uint64_t* samples = nullptr; // occlusion counter: samples passing the tests and not discarded
    bool count_early = false;    // samples counted at the early depth/stencil test
    // Sample position this pass draws, relative to the pixel centre, and the alpha that covers it (below 0: any)
    float msx = 0, msy = 0, ms_alpha = -1;
    uint32_t sample = 0, nsamples = 1; // and its number
    bool ms = false;                   // the samples have their own positions
    bool per_sample = false;           // and fragments are shaded at them
    uint32_t smask = kNone;            // fragment program output with the sample mask
    const Setup* qs = nullptr;         // primitive of the fragments, for interpolation ops
    Frags frags;
    uint32_t src1 = kNone;   // fragment program output with the second source colour
    uint32_t color0 = kNone; // fragment program output with the alpha of the coverage
    int32_t fbw = 0, fbh = 0;
    float zres = 0.0f;
    View views[abi::kPipeMaxViewports];
    uint32_t cur_view = 0; // of the primitive
    float line_w = 1, line_aw = 1, point_size = 1;
    bool line_aa = false, point_aa = false, point_round = false;
    bool point_grid = false, win_lower = false; // aliased points without sprites (GL 2.1 section 3.4.1), GL y against the rows
    uint64_t plane_mask = 0;
    bool flat_first = false, front_ccw = true, half_z = false, depth_clamp = false, fc_lower = false, pc_lower = false;
    bool split_polys = true; // quads and polygons as their triangles: filled only, a geometry batch or shader
    pipe::CoordRows fc{1.0f, 0.0f};

    uint32_t an = 0, instance = 0;
    float stip = 0; // line stipple counter of the current primitive (fragments, or distance for antialiased lines)
    int32_t aa = -1, ab = -1, af = -1;

    ~Ctx();
    void reset_for_draw();

    Vtx* vtx(int32_t slot) { return reinterpret_cast<Vtx*>(vbuf.data() + size_t(slot) * vstride); }

    bool setup(uint8_t* vr, uint64_t vsize, const pipe::State& s, const pipe::Draw& d);
    bool setup_targets();
    void setup_view(const pipe::View& s, View& w) const;
    bool setup_link();
    bool setup_vertex();
    bool setup_stage(ip::Machine& m, const ip::Program* p, uint32_t stage);
    void run();

    uint32_t view_of(uint32_t i) const { return i < st->views ? i : 0; }
    float dist(const Vtx* v, uint32_t p) const;
    uint64_t outcode(const Vtx* v) const;
    float line_dist(const Vtx* v, uint32_t p) const;
    uint64_t line_code(const Vtx* v) const;
    void to_window(Vtx* v) const;
    void shade(const int32_t* slots, const uint32_t* vids, uint32_t n);
    void store_vertex(ip::Machine& m, uint32_t l, Vtx* v, bool alive);
    void hand_over(ip::Machine& m, const Vec<uint32_t>& regs, uint32_t l, Vtx* v, bool alive);
    void patch_prims();
    bool control();
    void geometry(const int32_t* slots, uint32_t n);
    void emit(bool end, uint32_t stream);
    void put_adj(int32_t s);
    void strip_adj(uint32_t i, bool last);
    bool to_layer(uint32_t l);
    bool select(const Vtx* prov, Vtx** v, uint32_t n);
    bool culled(Vtx* const* v, uint32_t n) const;

    void put(int32_t s, bool last);
    uint8_t edge_bits(int32_t a, int32_t b, int32_t c, uint32_t m) {
        return static_cast<uint8_t>(m & (vtx(a)->edge | vtx(b)->edge << 1 | vtx(c)->edge << 2));
    }
    void restart();
    void carry();

    bool capture(const int32_t* slots, uint32_t n, uint32_t stream = 0);
    void tri(int32_t i0, int32_t i1, int32_t i2, uint8_t edges = 7, const Vtx* prov = nullptr);
    void quad(int32_t q0, int32_t q1, int32_t q2, int32_t q3, bool strip);
    void polygon_vertex(int32_t s, bool last);
    bool poly_room(uint32_t n);
    void face(Vtx** v, const uint8_t* ef, uint32_t n, const Vtx* prov, uint32_t apex, uint32_t prims);
    void line_prim(int32_t i0, int32_t i1);
    void point_prim(int32_t i0);
    Vtx* new_vtx();
    Vtx* lerp_vtx(const Vtx* a, const Vtx* b, float t);
    float on_grid(float w) const;
    // subpixel bits of the card's grid: the raster batch's, else rs.subpixel_bits
    uint32_t grid_bits() const { return batch && batch->subpixel_bits ? batch->subpixel_bits : st->rs.subpixel_bits; }
    int32_t grid_snap(float w, uint32_t bits) const { return st->rs.snap_floor ? gr::snap_floor(w, bits) : gr::snap(w, bits); }
    void polygon(Vtx* const* pv, const uint8_t* fl, uint32_t n, const Vtx* prov);
    void emit_geom(PipePrim prim, Vtx* const* v, uint32_t n);
    void line(const Vtx* a, const Vtx* b, bool front, float offset, const float* flat);
    void line_corner(const Vtx* a, const Vtx* b, float t, float* out, float& z, float& q) const;
    uint32_t clip_poly(Vtx* const* in, const uint8_t* fin, uint32_t n, Vtx** out, uint8_t* fout, uint32_t p, bool view);
    void point(const Vtx* v, bool front, float offset, const float* flat = nullptr);

    // Raster batch of converted primitives: a corner at window (x, y) with the values at window parameter t from a to b
    struct Corner {
        float x, y;
        const Vtx *a, *b;
        float t;
        float pc[2], aa[4]; // PointCoord, line coverage geometry
    };
    void batch_vertex(const Corner& c, float offset, bool front, const float* flat);
    void batch_quad(Corner* c, float offset, bool front, const float* flat);
    void batch_line(const Vtx* a, const Vtx* b, const int32_t* X, const int32_t* Y, const Tri& t, uint32_t count, bool front,
                    float offset, const float* flat);
    void raster(Tri& t);
    void prim_setup(const Tri& t);
    void interp(shader::Op op, uint32_t input, const ip::Reg* at, ip::Reg* dst) const;
    uint32_t coverage(const Tri& t, int32_t qx, int32_t qy, uint32_t cov, float* aa_cov) const;
    void quad(const Tri& t, const Setup& s, int32_t qx, int32_t qy, uint32_t cov, VF b1, VF b2);
    void quad_w(const Tri& t, const Setup& s, int32_t qx, int32_t qy, uint32_t cov, VF b1, VF b2, ip::Machine& wf, Frags& wfrags) const;
    uint32_t depth_stencil(const float* z, int32_t qx, int32_t qy, uint32_t mask, bool front) const;
    void flush(const Tri& t, const Setup& s) { flush_impl(t, s, fsm, frags, true); }
    void flush_w(const Tri& t, const Setup& s, ip::Machine& wf, Frags& wfrags) const {
        const_cast<Ctx*>(this)->flush_impl(t, s, wf, wfrags, false);
    }
    void flush_impl(const Tri& t, const Setup& s, ip::Machine& wf, Frags& wfrags, bool is_main);
    void output_impl(const Tri& t, uint32_t g, uint32_t mask, ip::Machine& wf, Frags& wfrags, bool is_main);
};

} // namespace detail
} // namespace gpu::sw
