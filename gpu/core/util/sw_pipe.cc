// Software execution of the programmable pipeline: setup, capabilities, shaders, draw entrypoints
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/util/sw_pipe_priv.h"
#include "core/util/prim_aa.h"
#include "core/util/sw_pipe_rast_jit.h"

namespace gpu::sw {

namespace detail {

Ctx::~Ctx() {
    ip::destroy(own_vs);
    ip::destroy(own_fs);
    ip::destroy(own_gs);
    ip::destroy(own_tc);
    ip::destroy(own_te);
    for (TexStage* t : tex) usr::free(t);
    for (ip::Machine::Context* c : tctx) gpu::destroy(c);
}

// Resets per-draw state while keeping Vec buffers, Machine register files, and TexStage slots allocated.
void Ctx::reset_for_draw() {
    ip::destroy(own_vs); own_vs = nullptr;
    ip::destroy(own_fs); own_fs = nullptr;
    ip::destroy(own_gs); own_gs = nullptr;
    ip::destroy(own_tc); own_tc = nullptr;
    ip::destroy(own_te); own_te = nullptr;
    for (ip::Machine::Context* c : tctx) gpu::destroy(c);
    tctx.clear();
    // setup_stage resets the ready mask on every bind. init_unit clears
    // each unit before its first use. Leave inactive sampler storage alone.
    for (StageMem& m : mem) m = StageMem{};
    batch = nullptr; geom = nullptr; batch_failed = false; bias_hw = false;
    vram = nullptr; vram_size = 0; st = nullptr; draw = pipe::Draw{};
    vsp = fsp = gsp = tcp = tep = lastp = nullptr;
    tins.clear(); pmem.clear(); tlink.clear();
    gins.clear();
    gprim_in = ginv_in = kNone; gcount = gn = gnext = 0;
    ga = gb = -1; in_gs = false;
    prim_id = 0; layers = 1; cur_layer = 0;
    prims = nullptr; fs_count = nullptr;
    vins.clear(); vouts.clear(); fins.clear();
    nattr = n_lin = n_np = n_flat = cd_off = ncd = vstride = nplanes_fs = 0;
    cull_mask = ncull = 0; depth_out = kNone;
    need_w = varying = fs_all = fs_pass = false;
    interp_fn = nullptr;
    interp_fn_affine = nullptr;
    interp_nv = 0;
    has_special_fins = false;
    ds_clamped_01 = false;
    static uint64_t next_draw_gen = 0;
    draw_gen = ++next_draw_gen;
    caps.clear(); cap_off = 0;
    for (uint32_t& v : so_verts) v = 0;
    for (bool& f : so_full) f = false;
    raster_on = false;
    scratch.clear(); planes.clear();
    scratch_used = scratch_cap = 0;
    // Hash entries are valid for one batch generation only.
    eslot.clear();
    poly[0].clear(); poly[1].clear(); pflag[0].clear(); pflag[1].clear();
    vpoly[0].clear(); vpoly[1].clear(); vflag[0].clear(); vflag[1].clear();
    snap.clear(); lcorner.clear(); pbuf.clear(); pvtx.clear(); pedge.clear(); pcount = 0;
    nrt = 0; ds = Ds{}; ds_on = early = false;
    samples = nullptr; count_early = false;
    msx = msy = 0; ms_alpha = -1;
    sample = 0; nsamples = 1; ms = per_sample = false;
    smask = kNone; qs = nullptr; frags = Frags{};
    src1 = color0 = kNone; fbw = fbh = 0; zres = 0.0f;
    cur_view = 0; line_w = line_aw = point_size = 1;
    line_aa = point_aa = point_round = point_grid = win_lower = false; plane_mask = 0;
    flat_first = false; front_ccw = true;
    half_z = depth_clamp = fc_lower = pc_lower = false;
    fc = {1.0f, 0.0f};
    an = instance = 0; stip = 0; aa = ab = af = -1;
}

// ---------------------------------------------------------------------------------------------
// Setup

namespace {

bool cbuf_bytes(const pipe::CBuf& cb, const uint8_t* vram, uint64_t vram_size, const uint8_t*& p, uint64_t& n) {
    if (cb.cpu) {
        p = cb.cpu, n = cb.bytes;
        return true;
    }
    if (cb.mem.vram >= vram_size || (!cb.bytes && !cb.mem.size)) return false;
    n = cb.bytes ? (cb.bytes < cb.mem.size ? cb.bytes : cb.mem.size) : cb.mem.size;
    if (n > vram_size - cb.mem.vram) n = vram_size - cb.mem.vram;
    p = mem_at(vram, cb.mem.vram);
    return true;
}

} // namespace

bool Ctx::setup_stage(ip::Machine& m, const ip::Program* p, uint32_t stage) {
    if (!m.bind(p)) return false;
    for (uint32_t b = 0; b < pipe::kMaxCbufs; ++b) {
        const uint8_t* bytes = nullptr;
        uint64_t n = 0;
        if (cbuf_bytes(st->cb[stage][b], vram, vram_size, bytes, n)) m.set_cbuf(static_cast<uint16_t>(b), bytes, n);
    }
    if (!tex[stage]) tex[stage] = static_cast<TexStage*>(usr::malloc(sizeof(TexStage)));
    if (!tex[stage]) return false;
    tex_stage_init(*tex[stage], vram, vram_size, st->tex[stage]);
    m.set_tex(tex_sample, tex[stage]);
    stage_mem_init(mem[stage], m, vram, vram_size, st->gfx_sbuf[stage], pipe::kMaxGfxStorageBufs, st->gfx_img[stage], pipe::kMaxGfxImages);
    return true;
}

bool Ctx::setup_targets() {
    const pipe::State& s = *st;
    fbw = fbh = kMaxDim, layers = kMaxDim;
    auto limit_layers = [&](const pipe::Surface& sf) {
        const uint64_t size = sf.mem.size < vram_size - sf.mem.vram ? sf.mem.size : vram_size - sf.mem.vram;
        uint32_t n = 1;
        const uint64_t last = uint64_t{sf.pitch} * sf.height; // a plane of one sample is shorter than the stride
        while (n < sf.layers && n * sf.layer_stride + last <= size) ++n;
        layers = n < layers ? n : layers;
    };
    bool any = false;
    nrt = 0;
    const ip::Info* fi = fsp ? &ip::info(fsp) : nullptr;
    for (uint32_t i = 0; i < s.ncolor && i < pipe::kMaxTargets; ++i) {
        const pipe::Surface& sf = s.color[i];
        ChanLayout cl;
        int32_t w, h;
        if (!sf.valid() || !chan_layout(sf.fmt, cl)) continue;
        const uint32_t bpp = pipe::fmt_info(sf.fmt).bytes;
        if (!surface_extent(sf, vram_size, bpp, w, h)) continue;
        any = true;
        fbw = w < fbw ? w : fbw, fbh = h < fbh ? h : fbh;
        uint32_t out = kNone;
        for (uint32_t o = 0; fi && o < fi->outputs; ++o)
            if (ip::output(fsp, o).sem == Sem::kColor && ip::output(fsp, o).index == (fi->color0_all ? 0u : i)) out = o;
        // GL 4.6 17.3.9: a logic op has no effect on float and sRGB targets, blending stays disabled
        pipe::Blend b = s.blend[i];
        const pipe::FmtInfo& info = pipe::fmt_info(sf.fmt);
        const bool logic = b.logic && info.kind != pipe::kFloat && !info.srgb;
        b.enable = b.enable && !b.logic;
        uint8_t all[16]; // whole pixels: bits of no channel (X) are kept
        Rt& r = rt[nrt];
        for (uint32_t k = 0; k < 16; ++k) all[k] = k < bpp ? 0xff : 0;
        chan_mask(cl, b.color_mask & 0xf, r.wmask);
        bool used = false, full = true;
        for (int k = 0; k < 16; ++k) used |= r.wmask[k] != 0, full &= r.wmask[k] == all[k];
        bool unorm = false;
        if (out == kNone || !used || !select_rt(sf.fmt, b.enable, r.quad, unorm)) continue;
        r.group = nullptr;
        if (logic) {
            select_rt(sf.fmt, false, r.store, unorm);
            r.quad = rt_logic;
        } else if (RtFn jfn = jit_rop::lookup_rt(sf.fmt, b, full)) {
            r.quad = jfn;
            r.group = jit_rop::lookup_rt_group(sf.fmt, b, full);
        }
        r.base = r.base0 = mem_at(vram, sf.mem.vram), r.layer_stride = sf.layer_stride;
        limit_layers(sf);
        r.pitch = sf.pitch, r.bpp = bpp, r.out = out, r.blend = b, r.full = full;
        const bool snorm = info.kind == pipe::kSnorm;
        for (int k = 0; k < 4; ++k) r.bc[k] = unorm || snorm ? fm::clamp(s.blend_color[k], snorm ? -1.0f : 0.0f, 1.0f) : s.blend_color[k];
        ++nrt;
    }
    ds_on = false;
    if (s.zs.valid() && (s.zs.codec || select_ds(s.zs.fmt))) {
        int32_t w, h;
        const uint32_t bpp = s.zs.codec ? 4u : pipe::fmt_info(s.zs.fmt).bytes;
        if (surface_extent(s.zs, vram_size, bpp, w, h)) {
            any = true;
            fbw = w < fbw ? w : fbw, fbh = h < fbh ? h : fbh;
            auto plane = [&](const pipe::Surface& a, uint32_t offset) {
                limit_layers(a);
                auto* base = mem_at(vram, a.mem.vram) + offset;
                return DsPlane{base, base, a.layer_stride, a.pitch, a.codec ? 4u : pipe::fmt_info(a.fmt).bytes};
            };
            ds.z = plane(s.zs, 0), ds.codec = s.zs.codec;
            ds.test = s.ds.depth_test, ds.write = s.ds.depth_write, ds.zfunc = s.ds.depth_func;
            ds.stencil = s.ds.stencil && (s.zs.codec && !s.stencil.valid() ? s.zs.codec->s_bits != 0 : pipe::fmt_has_stencil(pipe::stencil_target(s).fmt));
            ds.separate = {};
            if (ds.stencil && s.stencil.valid()) {
                const auto& a = s.stencil;
                if (!surface_extent(a, vram_size, pipe::fmt_info(a.fmt).bytes, w, h)) return false;
                fbw = w < fbw ? w : fbw, fbh = h < fbh ? h : fbh;
                ds.separate = plane(a, stencil_byte(a.fmt));
            }
            ds.face[0] = s.ds.front, ds.face[1] = s.ds.back;
            ds.bounds = s.ds.bounds, ds.zmin = s.ds.zmin, ds.zmax = s.ds.zmax;
            ds.quad = ds.codec ? ds_codec_quad : select_ds(s.zs.fmt, ds.stencil || ds.bounds); // z_quad has no bounds test
            if (!ds.codec && !ds.stencil && !ds.bounds && ds.test) {
                if (DsFn jds = jit_rop::lookup_ds(s.zs.fmt, ds.zfunc, ds.write)) {
                    ds.quad = jds;
                    ds_clamped_01 = (s.zs.fmt == PipeFmt::kZ24UnormS8Uint || s.zs.fmt == PipeFmt::kZ16Unorm);
                }
            }
            ds_on = ds.test || ds.stencil || ds.bounds;
            // Two unorm steps: one step at z >= 0.5 can round to the same stored value (rounded conversion)
            zres = ds.codec ? 0.0f : s.zs.fmt == PipeFmt::kZ16Unorm ? 2.0f / 65536.0f : s.zs.fmt == PipeFmt::kZ24UnormS8Uint ? 2.0f / 16777216.0f : 0.0f;
        }
    }
    if (!ds_on && s.zs.fmt != PipeFmt::kZ32Float && s.zs.fmt != PipeFmt::kZ32FloatS8X24Uint) zres = zres ? zres : 2.0f / 16777216.0f;
    // without targets the area is the viewport cut by the scissor (kMaxDim), all layers
    bool bound = s.zs.valid();
    for (uint32_t i = 0; i < s.ncolor && i < pipe::kMaxTargets; ++i) bound |= s.color[i].valid();
    any |= !bound;
    return any && (nrt || ds_on || samples || (fi && fi->stores));
}

bool Ctx::setup_link() {
    const pipe::State& s = *st;
    const ip::Info& vi = ip::info(lastp);
    auto vs_find = [&](Sem sem, uint8_t idx) { return ip::find_output(lastp, sem, idx); };
    // FS inputs: linked varyings grouped smooth | noperspective | flat, then clip distances.
    fins.clear();
    uint32_t cnt[3] = {0, 0, 0};
    const uint32_t nin = fsp ? ip::info(fsp).inputs : 0;
    for (int pass = 0; pass < 2; ++pass) {
        uint32_t next[3] = {0, cnt[0], cnt[0] + cnt[1]};
        for (uint32_t i = 0; i < nin; ++i) {
            const shader::Io& io = ip::input(fsp, i);
            FsIn in{i, kFsConst, io.interp == Interp::kNoPerspective, kNone, kNone};
            if (io.sem == Sem::kFragCoord) in.kind = kFsFragCoord;
            else if (io.sem == Sem::kFrontFace) in.kind = kFsFrontFace;
            else if (io.sem == Sem::kPointCoord) in.kind = kFsPointCoord;
            else if (io.sem == Sem::kPrimitiveId && !gsp) in.kind = kFsPrimId;
            else if (io.sem == Sem::kLayer) in.kind = kFsLayer;
            else if (io.sem == Sem::kViewport) in.kind = kFsView;
            else if (io.sem == Sem::kSamplePos) in.kind = kFsSamplePos;
            else if (io.sem == Sem::kHelper) in.kind = kFsHelper;
            else if (batch && batch->prims && line_aa && io.sem == Sem::kGeneric && io.index == core::util::kLineVarying)
                in.kind = kFsLineAa;
            else if (vs_find(io.sem, io.index) != kNone) {
                const bool flat = io.interp == Interp::kFlat || io.sem == Sem::kPrimitiveId || (io.sem == Sem::kColor && (s.rs.flags & abi::kPipeRsFlatShade));
                const uint32_t g = flat ? 2 : io.interp == Interp::kNoPerspective ? 1 : 0;
                const bool two = io.sem == Sem::kColor && (s.rs.flags & abi::kPipeRsTwoSide) &&
                                 vs_find(Sem::kBackColor, io.index) != kNone;
                in.kind = g == 2 ? kFsFlat : kFsVary;
                if (pass == 0) {
                    cnt[g] += two ? 8 : 4;
                } else {
                    in.off = next[g], in.off_back = two ? next[g] + 4 : next[g];
                    next[g] += two ? 8 : 4;
                }
            }
            if (pass == 1 && !fins.push(in)) return false;
        }
    }
    interp_fn = nullptr;
    interp_fn_affine = nullptr;
    interp_nv = 0;
    has_special_fins = false;
    ds_clamped_01 = false;
    static uint64_t next_draw_gen = 0;
    draw_gen = ++next_draw_gen;
    uint32_t np_mask = 0;
    for (const FsIn& in : fins) {
        if (in.kind == kFsVary && interp_nv < 32) {
            if (in.np) np_mask |= 1u << interp_nv;
            interp_reg[interp_nv++] = in.reg;
        } else if (in.kind == kFsFragCoord || in.kind == kFsHelper || in.kind == kFsPointCoord) {
            has_special_fins = true;
        }
    }
    if (interp_nv > 0 && interp_nv <= 32) {
        interp_fn = jit_rop::lookup_interp(interp_nv, np_mask, false);
        interp_fn_affine = jit_rop::lookup_interp(interp_nv, np_mask, true);
    }
    cull_mask = 0;
    for (uint32_t o = 0; o < vi.outputs; ++o)
        if (ip::output(lastp, o).sem == Sem::kCullDist && ip::output(lastp, o).index < 2)
            cull_mask |= uint32_t{ip::output(lastp, o).mask} << (4 * ip::output(lastp, o).index);
    ncull = static_cast<uint32_t>(__builtin_popcount(cull_mask));
    n_lin = cnt[0], n_np = cnt[0] + cnt[1], n_flat = n_np + cnt[2], cd_off = n_flat, nattr = cd_off + ncd + ncull;
    caps.clear(), cap_off = nattr;
    uint32_t words = 0;
    for (uint32_t i = 0; s.so.nbuf && i < s.so.ndecl; ++i) {
        const pipe::StreamDecl& d = s.so.decl[i];
        if (!caps.push({vs_find(d.sem, d.index), d})) return false;
        words += d.count;
    }
    words += nattr;
    if (tep) {
        const ip::Info &ci = ip::info(tcp), &ei = ip::info(tep);
        if (!tins.resize(ci.inputs) || !pmem.resize(ip::patch_words(ci))) return false;
        for (uint32_t i = 0; i < ci.inputs; ++i) {
            const shader::Io& io = ip::input(tcp, i);
            tins[i] = shader::prim_input(io.sem) ? kNone : ip::find_output(vsp, io.sem, io.index);
        }
        for (uint32_t i = 0; i < ei.inputs; ++i) {
            const shader::Io& io = ip::input(tep, i);
            const bool own = shader::prim_input(io.sem) && !shader::patch_io(io.sem); // set with the patch or the point
            if (!own && !tlink.push({i, ip::find_output(tcp, io.sem, io.index), shader::patch_io(io.sem)})) return false;
        }
        if (4 * ci.inputs > words) words = 4 * ci.inputs;
    }
    if (gsp) {
        const uint32_t n = ip::info(gsp).inputs;
        if (!gins.resize(n)) return false;
        for (uint32_t i = 0; i < n; ++i) {
            const shader::Io& io = ip::input(gsp, i);
            gins[i] = shader::prim_input(io.sem) ? kNone : ip::find_output(tep ? tep : vsp, io.sem, io.index);
            if (io.sem == Sem::kPrimitiveId) gprim_in = i;
            if (io.sem == Sem::kInvocationId) ginv_in = i;
        }
        if (4 * n > words) words = 4 * n;
    }
    vstride = kHdr + ((words + 3) & ~3u);
    nplanes_fs = 0;
    for (FsIn& in : fins) {
        need_w |= in.kind == kFsFragCoord;
        if (in.kind != kFsVary) continue;
        in.plane = nplanes_fs, nplanes_fs += 12;
    }

    auto fs_dst = [&](const shader::Io& io, uint32_t (&dst)[4]) { // where the FS input linked to a distance starts
        for (const FsIn& in : fins) {
            if (in.kind != kFsVary && in.kind != kFsFlat) continue;
            const shader::Io& fio = ip::input(fsp, in.reg);
            if (fio.sem == io.sem && fio.index == io.index)
                for (uint32_t c = 0; c < 4; ++c) dst[c] = in.off + c;
        }
        return dst[0] != kNone;
    };
    // VS outputs: position, point size, linked varyings (front and back colors), clip distances.
    vouts.clear();
    for (uint32_t o = 0; o < vi.outputs; ++o) {
        const shader::Io& io = ip::output(lastp, o);
        VsOut vo{o, kOutAttr, {kNone, kNone, kNone, kNone}};
        if (io.sem == Sem::kPosition) {
            vo.kind = kOutPos;
        } else if (io.sem == Sem::kPointSize) {
            if (!(s.rs.flags & abi::kPipeRsProgPointSize)) continue;
            vo.kind = kOutPsize;
        } else if (io.sem == Sem::kLayer) {
            vo.kind = kOutLayer;
        } else if (io.sem == Sem::kViewport) {
            vo.kind = kOutView;
        } else if (io.sem == Sem::kCullDist && io.index < 2) {
            VsOut vc{o, kOutAttr, {kNone, kNone, kNone, kNone}};
            for (uint32_t c = 0; c < 4; ++c) {
                const uint32_t g = 4u * io.index + c;
                if (cull_mask >> g & 1) vc.dst[c] = cd_off + ncd + static_cast<uint32_t>(__builtin_popcount(cull_mask & ((1u << g) - 1)));
            }
            if (!vouts.push(vc)) return false;
            if (!fs_dst(io, vo.dst)) continue;
        } else if (io.sem == Sem::kClipDist) {
            for (uint32_t c = 0; c < 4; ++c) {
                const uint32_t g = 4u * io.index + c;
                if (g < 32 && (s.rs.clip_mask >> g & 1))
                    vo.dst[c] = cd_off + static_cast<uint32_t>(__builtin_popcount(s.rs.clip_mask & ((1u << g) - 1)));
            }
            VsOut vf{o, kOutAttr, {kNone, kNone, kNone, kNone}};
            if (fs_dst(io, vf.dst) && !vouts.push(vf)) return false;
        } else {
            const bool back = io.sem == Sem::kBackColor;
            if (back && !(s.rs.flags & abi::kPipeRsTwoSide)) continue;
            for (const FsIn& in : fins) {
                if (in.kind != kFsVary && in.kind != kFsFlat) continue;
                const shader::Io& fio = ip::input(fsp, in.reg);
                if (fio.index != io.index || (back ? fio.sem != Sem::kColor : fio.sem != io.sem)) continue;
                const uint32_t base = back ? in.off_back : in.off;
                for (uint32_t c = 0; c < 4; ++c) vo.dst[c] = base + c;
            }
            if (vo.dst[0] == kNone) continue;
        }
        if (vo.kind == kOutAttr && vo.dst[0] != kNone && vo.dst[1] == vo.dst[0] + 1 &&
            vo.dst[2] == vo.dst[0] + 2 && vo.dst[3] == vo.dst[0] + 3) vo.kind = kOutVec;
        if (!vouts.push(vo)) return false;
    }
    return true;
}

bool Ctx::setup_vertex() {
    const pipe::State& s = *st;
    const ip::Info& vi = ip::info(vsp);
    vins.clear();
    for (uint32_t i = 0; i < vi.inputs; ++i) {
        const shader::Io& io = ip::input(vsp, i);
        VsIn in{};
        in.reg = i, in.kind = kInConst;
        if (io.sem == Sem::kVertexId) {
            in.kind = kInVertexId;
        } else if (io.sem == Sem::kInstanceId) {
            in.kind = kInInstanceId;
        } else {
            const uint32_t loc = io.index;
            in.value[3] = u(1.0f);
            if (loc < pipe::kMaxAttribs)
                for (int c = 0; c < 4; ++c) in.value[c] = s.attrib_value[loc][c];
            for (uint32_t a = 0; a < s.nattrib && a < pipe::kMaxAttribs; ++a) {
                const pipe::Attrib& at = s.attrib[a];
                if (at.location != loc || at.slot >= pipe::kMaxVertexBuffers || !pipe::fmt_is_vertex(at.fmt)) continue;
                const pipe::VertexBuffer& vb = s.vb[at.slot];
                in.kind = kInFetch, in.fmt = at.fmt, in.offset = at.offset, in.stride = vb.stride, in.divisor = vb.divisor;
                in.base = nullptr, in.size = 0;
                if (vb.mem.vram < vram_size) {
                    in.base = mem_at(vram, vb.mem.vram);
                    in.size = vb.mem.size < vram_size - vb.mem.vram ? vb.mem.size : vram_size - vb.mem.vram;
                }
            }
        }
        if (!vins.push(in)) return false;
    }
    return true;
}

void Ctx::setup_view(const pipe::View& s, View& w) const {
    const pipe::Viewport& v = s.vp; // clamped to a sane range
    const float lim = 2.0f * kMaxDim;
    const float vx = fm::clamp(v.x, -lim, lim), vy = fm::clamp(v.y, -lim, lim);
    const float vw = fm::clamp(v.w, 0.0f, lim), vh = fm::clamp(v.h, -lim, lim);
    w.on = vw > 0.0f && vh != 0.0f && !fm::isnan(vh);
    if (!w.on) return;
    w.sx = vw * 0.5f, w.cx = vx + w.sx, w.sy = vh * 0.5f, w.cy = vy + w.sy;
    const float zn = fm::clamp(v.znear, 0.0f, 1.0f), zf = fm::clamp(v.zfar, 0.0f, 1.0f);
    w.sz = half_z ? zf - zn : (zf - zn) * 0.5f, w.cz = half_z ? zn : zn + w.sz;
    const gr::Range zr = gr::depth_range(zn, zf, depth_clamp);
    w.zlo = zr.lo, w.zhi = zr.hi;
    w.gxlo = (-kGuard - w.cx) / w.sx, w.gxhi = (kGuard - w.cx) / w.sx;
    const float ya = (-kGuard - w.cy) / w.sy, yb = (kGuard - w.cy) / w.sy;
    w.gylo = fm::min(ya, yb), w.gyhi = fm::max(ya, yb);
    if (batch && batch->clip_to_view) {
        w.gxlo = w.gylo = -1.0f;
        w.gxhi = w.gyhi = 1.0f;
    }

    // Render areas: framebuffer and scissor; triangles and lines are also bound to the viewport.
    w.point = {0, 0, fbw, fbh};
    if (s.scissor_en) {
        const int64_t x1 = int64_t{s.scissor.x} + s.scissor.w, y1 = int64_t{s.scissor.y} + s.scissor.h;
        w.point.x0 = s.scissor.x < uint32_t(fbw) ? int32_t(s.scissor.x) : fbw;
        w.point.y0 = s.scissor.y < uint32_t(fbh) ? int32_t(s.scissor.y) : fbh;
        w.point.x1 = x1 < fbw ? int32_t(x1) : fbw;
        w.point.y1 = y1 < fbh ? int32_t(y1) : fbh;
    }
    auto vp_rect = [&](float grow) {
        const float x0 = fm::ceil(vx - grow - 0.5f), x1 = fm::ceil(vx + vw + grow - 0.5f);
        const float y0 = fm::ceil(fm::min(vy, vy + vh) - grow - 0.5f), y1 = fm::ceil(fm::max(vy, vy + vh) + grow - 0.5f);
        Rect32 r = w.point;
        r.x0 = fm::max(float(r.x0), x0) > float(r.x0) ? int32_t(x0) : r.x0;
        r.y0 = fm::max(float(r.y0), y0) > float(r.y0) ? int32_t(y0) : r.y0;
        r.x1 = x1 < float(r.x1) ? int32_t(x1) : r.x1;
        r.y1 = y1 < float(r.y1) ? int32_t(y1) : r.y1;
        return r;
    };
    w.tri = vp_rect(0.0f);
    w.line = vp_rect(fm::ceil(fm::max(line_w, line_aw) * 0.5f) + 2.0f);
}

bool Ctx::setup(uint8_t* vr, uint64_t vsize, const pipe::State& s, const pipe::Draw& d) {
    vram = vr, vram_size = vsize, st = &s, draw = d;
    if (s.vs) vsp = reinterpret_cast<const Shader*>(s.vs)->prog;
    else if (s.vs_ir) vsp = own_vs = ip::create(*s.vs_ir);
    if (s.fs) fsp = reinterpret_cast<const Shader*>(s.fs)->prog;
    else if (s.fs_ir) fsp = own_fs = ip::create(*s.fs_ir);
    if (s.gs) gsp = reinterpret_cast<const Shader*>(s.gs)->prog;
    else if (s.gs_ir) gsp = own_gs = ip::create(*s.gs_ir);
    if (!vsp || ip::info(vsp).stage != shader::Stage::kVertex) return false;
    if (gsp ? ip::info(gsp).stage != shader::Stage::kGeometry : s.gs || s.gs_ir) return false;
    if (s.tes) tep = reinterpret_cast<const Shader*>(s.tes)->prog;
    else if (s.tes_ir) tep = own_te = ip::create(*s.tes_ir);
    if (s.tcs) tcp = reinterpret_cast<const Shader*>(s.tcs)->prog;
    else if (s.tcs_ir) tcp = own_tc = ip::create(*s.tcs_ir);
    if (tep ? ip::info(tep).stage != shader::Stage::kTessEval || !tcp || ip::info(tcp).stage != shader::Stage::kTessCtrl
            : tcp || s.tes || s.tes_ir || s.tcs || s.tcs_ir)
        return false;
    if ((draw.prim == PipePrim::kPatches) != (tep != nullptr) || !s.patch_vertices || s.patch_vertices > shader::kMaxPatchVertices) return false;
    lastp = gsp ? gsp : tep ? tep : vsp;
    if (fsp && ip::info(fsp).stage != shader::Stage::kFragment) return false;
    raster_on = setup_targets() && !(s.rs.flags & abi::kPipeRsDiscard);
    const bool stores = !sample && (ip::info(vsp).stores || (gsp && ip::info(gsp).stores) || (tep && (ip::info(tcp).stores || ip::info(tep).stores)));
    const bool visible = s.so.nbuf || prims || stores; // without rasterization
    if (!raster_on && !visible) return true;

    const pipe::Raster& rs = s.rs;
    ncd = static_cast<uint32_t>(__builtin_popcount(rs.clip_mask));
    flat_first = rs.flags & abi::kPipeRsFlatFirst, front_ccw = rs.flags & abi::kPipeRsFrontCcw;
    half_z = rs.flags & abi::kPipeRsClipHalfZ, depth_clamp = rs.flags & abi::kPipeRsDepthClamp;
    fc = pipe::coord_rows(rs.flags, rs.coord_row, static_cast<uint32_t>(fbh));
    fc_lower = rs.flags & abi::kPipeRsFragCoordLowerLeft, pc_lower = rs.flags & abi::kPipeRsPointSpriteLowerLeft;
    line_w = fm::clamp(fm::round_even(rs.line_width), 1.0f, kMaxWide);
    // Multisample rasterization ignores LINE_SMOOTH (GL 4.6 section 14.5.4) and covers the samples inside the circle of a
    // point that is no sprite (GL 2.1 section 3.3.3) without changing alpha; passes of sample planes have ms
    const bool ms_rast = ms || ((rs.flags & abi::kPipeRsMultisample) && pipe::target_samples(s) > 1);
    const bool sprite = rs.flags & abi::kPipeRsPointSprite;
    line_aa = (rs.flags & abi::kPipeRsLineSmooth) && !ms_rast, point_aa = (rs.flags & abi::kPipeRsPointSmooth) && !ms_rast;
    point_round = ms_rast && ((rs.flags & abi::kPipeRsPointSmooth) || !sprite);
    point_grid = !sprite && !point_aa && !point_round, win_lower = rs.flags & abi::kPipeRsWindowLowerLeft;
    line_aw = fm::clamp(rs.line_width, 1.0f, kMaxWide); // antialiased widths are not rounded
    point_size = fm::clamp(rs.point_size, 1.0f, kMaxWide);

    plane_mask = 0x4f | (depth_clamp ? 0 : 0x30);
    for (uint32_t k = 0; k < ncd; ++k) plane_mask |= 1ull << (kPlaneUser + k);
    bool any = false;
    for (uint32_t i = 0; i < s.views; ++i) setup_view(pipe::view(s, i), views[i]), any |= views[i].on;
    raster_on = raster_on && any;
    if (!raster_on && !visible) return true;

    for (uint32_t i = 0; i < shader::kMaxVertexStreams; ++i) so_verts[i] = s.so.vertices[i];
    if (!setup_link() || !setup_vertex() || !setup_stage(vm, vsp, 0)) return false;
    if (gsp && !setup_stage(gm, gsp, pipe::kStageGs)) return false;
    if (tep && (!setup_stage(tcm, tcp, pipe::kStageTcs) || !setup_stage(tem, tep, pipe::kStageTes))) return false;
    gm.set_emit([](void* c, uint32_t lanes, bool end, uint32_t stream) { if (lanes & 1) static_cast<Ctx*>(c)->emit(end, stream); }, this);
    // Hardware raster batches use the linked varyings, but never execute
    // the fragment program or need its texture and register storage here.
    if (fsp && !batch && !geom) {
        const ip::Info& fi = ip::info(fsp);
        if (!setup_stage(fsm, fsp, 1)) return false;
        fs_all = fi.derivs || fi.straight;
        fs_pass = fi.pass && !line_aa && !point_aa && !st->ms.alpha_to_one; // those change the colours
        // Sample shading only with multisample rasterization (GL 4.6 section 14.3.1.1)
        per_sample = ms && (fi.per_sample || st->ms.per_sample(nsamples));
        for (uint32_t o = 0; o < fi.outputs; ++o)
            if (ip::output(fsp, o).sem == Sem::kDepth) depth_out = o;
            else if (ip::output(fsp, o).sem == Sem::kColor && !ip::output(fsp, o).index) color0 = o;
            else if (ip::output(fsp, o).sem == Sem::kColor1) src1 = o;
            else if (ip::output(fsp, o).sem == Sem::kSampleMask) smask = o;
        fsm.set_interp([](void* c, shader::Op op, uint32_t i, const ip::Reg* at, ip::Reg* d) { static_cast<Ctx*>(c)->interp(op, i, at, d); }, this);
        // Tests before the shader: asked for, or without a difference to tests after it
        early = ds_on && (fi.early_depth || (depth_out == kNone && !fi.stores && !fi.kills && ms_alpha < 0.0f && smask == kNone));
        if (fi.early_depth) depth_out = kNone; // the shader's depth has no effect then
        // An explicit early test counts covered samples before discard even
        // when depth and stencil are disabled and every sample passes.
        count_early = fi.early_depth;
        for (const FsIn& in : fins) {
            const Sem sem = ip::input(fsp, in.reg).sem;
            ip::Reg v{};
            if (in.kind == kFsSamplePos) {
                const float y = fc.scale < 0.0f ? 0.5f - msy : 0.5f + msy;
                for (uint32_t l = 0; l < ip::kLanes; ++l) v.v[0][l] = u(0.5f + msx), v.v[1][l] = u(y);
            } else if (sem == Sem::kSampleId || sem == Sem::kSampleMask) {
                // without multisample rasterization sample 0 and bit 0 of the mask (GL 4.6 section 15.2.2)
                for (auto& c : v.v)
                    for (uint32_t& x : c) x = sem == Sem::kSampleId ? (ms ? sample : 0) : ms ? 1u << sample : 1u;
            } else if (in.kind == kFsConst) {
                for (uint32_t& x : v.v[3]) x = u(1.0f);
            } else {
                continue;
            }
            for (uint32_t g = 0; g < ip::kGroups; ++g) *fsm.in(in.reg, 0, g) = v;
        }
    } else {
        early = count_early = ds_on;
    }

    if (geom) {
        if (geom->nparams > 32) return false;
        for (uint32_t p = 0; p < geom->nparams; ++p) {
            const uint32_t fi = geom->params[p];
            geom_off[p] = fi < fins.size() && (fins[fi].kind == kFsVary || fins[fi].kind == kFsFlat) ? fins[fi].off : kNone;
        }
    }
    if (batch && batch->prims) {
        // Kinds of the converted primitives; one render area for all of them
        const uint8_t kinds = batch_kinds(s, draw);
        batch->kinds = kinds;
        batch->offset_baked = !bias_hw || (kinds & (kBatchLines | kBatchPoints));
        const Rect32* r = nullptr;
        for (uint8_t k = 0; k < 3; ++k) {
            if (!(kinds >> k & 1)) continue;
            const View& w = views[0];
            const Rect32* n = k == 0 ? &w.tri : k == 1 ? &w.line : &w.point;
            if (r && (r->x0 != n->x0 || r->y0 != n->y0 || r->x1 != n->x1 || r->y1 != n->y1)) return false;
            r = n;
        }
        if (batch->selected) {
            if (batch->selected > kMaxRasterInputs || batch->selected > fins.size()) return false;
            FsIn chosen[kMaxRasterInputs];
            for (unsigned i = 0; i < batch->selected; ++i) {
                if (batch->selection[i] >= fins.size()) return false;
                chosen[i] = fins[batch->selection[i]];
            }
            fins.resize(batch->selected);
            for (unsigned i = 0; i < batch->selected; ++i) fins[i] = chosen[i];
        }
        batch->input = 0u;
        batch->perspective = false;
        if (fins.empty()) {
            batch->ninputs = 1u;
            batch->inputs[0] = RasterInput{};
        } else {
            if (fins.size() > kMaxRasterInputs) return false;
            batch->ninputs = static_cast<uint32_t>(fins.size());
            for (uint32_t i = 0; i < batch->ninputs; ++i) {
                const FsIn& fi = fins[i];
                if (fi.kind != kFsVary && fi.kind != kFsFlat && fi.kind != kFsFragCoord && fi.kind != kFsPointCoord && fi.kind != kFsLineAa &&
                    fi.kind != kFsFrontFace)
                    return false;
                const bool np = fi.kind != kFsVary || fi.np;
                batch->inputs[i] = {fi.off, fi.off_back, fi.kind == kFsFlat, np};
                batch->perspective |= !np;
            }
        }
        if (!r) return true;
        if (r->x1 <= r->x0 || r->y1 <= r->y0) return true;
        batch->clip = {uint32_t(r->x0), uint32_t(r->y0), uint32_t(r->x1 - r->x0), uint32_t(r->y1 - r->y0)};
    } else if (batch) {
        if (fins.empty()) {
            // A fragment shader without inputs still occupies one hardware
            // varying slot; feed it a constant zero varying.
            batch->input = 0u;
            batch->ninputs = 1u;
            batch->inputs[0] = RasterInput{};
            batch->perspective = false;
        } else {
            if (batch->input >= fins.size()) return false;
            if (batch->ninputs == 0u) {
                const FsIn& in = fins[batch->input];
                if (in.kind != kFsFlat && (in.kind != kFsVary || in.np)) return false;
                batch->ninputs = 1u;
                batch->inputs[0] = {in.off, in.off_back, in.kind == kFsFlat, in.np};
                batch->perspective = in.kind == kFsVary && !in.np;
            } else {
                if (batch->ninputs > kMaxRasterInputs || batch->ninputs > fins.size()) return false;
                for (uint32_t i = 0; i < batch->ninputs; ++i) {
                    const FsIn& fi = fins[i];
                    if (fi.kind != kFsFlat && fi.kind != kFsVary && fi.kind != kFsFragCoord)
                        return false;
                    const bool np = fi.kind == kFsFragCoord || fi.np;
                    batch->inputs[i] = {fi.off, fi.off_back, fi.kind == kFsFlat, np};
                    if (i && (fi.kind == kFsFlat) != (fins[0].kind == kFsFlat)) return false;
                    const bool np0 = fins[0].kind == kFsFragCoord || fins[0].np;
                    if (i && np != np0) return false;
                }
                const FsIn& in = fins[batch->input];
                batch->perspective = in.kind == kFsVary && !in.np;
            }
        }
        const auto& r = views[0].tri;
        if (r.x1 <= r.x0 || r.y1 <= r.y0) return true;
        batch->clip = {uint32_t(r.x0), uint32_t(r.y0), uint32_t(r.x1 - r.x0), uint32_t(r.y1 - r.y0)};
    }
    const uint32_t nplanes = kPlaneUser + ncd, maxpoly = 3 + nplanes;
    scratch_cap = 2 * nplanes + 9; // and the ends of a clipped polygon edge
    // A single batch has no carry-out. GS and tessellation use fixed
    // scratch slots beyond the regular vertex range.
    const uint32_t slots = !gsp && !tep && d.count <= kBatch ? kCarry + d.count : kTessBase;
    // Indexed lists can reference far fewer vertices than indices.
    // Reuse the scratch slots if every varying is overwritten by the VS.
    // Preserve zero initialization for missing outputs and sparse links.
    unsigned written = 0;
    if (batch && !ncd && !ncull && nattr <= 32 * 4)
        for (const auto& o : vouts)
            if (o.kind == kOutVec && !(o.dst[0] & 3u) && o.dst[0] < nattr)
                written |= 1u << (o.dst[0] / 4);
    const bool complete = batch && !ncd && !ncull && 4u * __builtin_popcount(written) == nattr;
    if (!complete) vbuf.clear();
    const size_t words = size_t(slots) * vstride;
    if ((vbuf.size() < words && !vbuf.resize(words)) || !scratch.resize(size_t(scratch_cap) * vstride) ||
        (!batch && !planes.resize(nplanes_fs + 4)) || !eslot.resize(d.count < kBatch ? d.count : kBatch) ||
        (d.indexed && !hash.resize(1u << kHashBits)) ||
        !poly[0].resize(maxpoly) || !poly[1].resize(maxpoly) || !pflag[0].resize(maxpoly) || !pflag[1].resize(maxpoly) ||
        !vpoly[0].resize(maxpoly + 4) || !vpoly[1].resize(maxpoly + 4) || !vflag[0].resize(maxpoly + 4) || !vflag[1].resize(maxpoly + 4) ||
        !snap.resize(2 * maxpoly) || (!batch && !lcorner.resize(size_t(4) * n_np)))
        return false;
    run();
    return true;
}

} // namespace detail

using namespace detail;

void sw_pipe_caps(abi::PipeCaps& c) {
    c.level = static_cast<uint32_t>(abi::PipeLevel::kSm4);
    c.features = abi::kPipeFeatVertexHw | abi::kPipeFeatFlowControl | abi::kPipeFeatVsTexture | abi::kPipeFeatInteger |
                 abi::kPipeFeatNpot | abi::kPipeFeatTex3d | abi::kPipeFeatTexCube | abi::kPipeFeatTexArray |
                 abi::kPipeFeatTexFloat | abi::kPipeFeatRtFloat | abi::kPipeFeatTexCompressed |
                 abi::kPipeFeatInstancing | abi::kPipeFeatIndepBlend | abi::kPipeFeatDepthClamp | abi::kPipeFeatShadow |
                 abi::kPipeFeatDepthFloat | abi::kPipeFeatSrgb | abi::kPipeFeatFmtWide | abi::kPipeFeatStreamOut |
                 abi::kPipeFeatTexRgtc | abi::kPipeFeatTexCubeArray | abi::kPipeFeatTexMs |
                 abi::kPipeFeatCubeFaces | abi::kPipeFeatCompute | abi::kPipeFeatGeometry | abi::kPipeFeatTexOffset |
                 abi::kPipeFeatDualSrc;
    c.features2 = abi::kPipeFeat2SrgbRender | abi::kPipeFeat2SampleShading | abi::kPipeFeat2MultiViewport | abi::kPipeFeat2VertexLayer |
                  abi::kPipeFeat2TexBptc | abi::kPipeFeat2TexEtc2 | abi::kPipeFeat2EmptySamples | abi::kPipeFeat2MirrorClamp |
                  abi::kPipeFeat2CullDistance | abi::kPipeFeat2Tessellation | abi::kPipeFeat2FragmentStores | abi::kPipeFeat2VertexStores |
                  abi::kPipeFeat2ShaderPrecision | abi::kPipeFeat2GroupVote | abi::kPipeFeat2FineDerivatives |
                  abi::kPipeFeat2TargetReads | abi::kPipeFeat2HelperInput | abi::kPipeFeat2FloatExchange |
                  abi::kPipeFeat2PipelineStats | abi::kPipeFeat2DepthBounds | abi::kPipeFeat2Doubles | abi::kPipeFeat2DoubleFma;
    c.features2 |= abi::kPipeFeat2Tex3dTarget;
    c.max_patch_vertices = shader::kMaxPatchVertices, c.max_tess_level = shader::kMaxTessLevel;
    c.max_tess_vec4s = 32, c.max_patch_vec4s = 32, c.max_tess_total_vec4s = 1024;
    c.max_gather_comps = 4, c.max_vertex_streams = shader::kMaxVertexStreams;
    c.max_gs_vertices = shader::kMaxGsVertices, c.max_gs_vec4s = 4096, c.max_gs_inputs = c.max_gs_outputs = 32;
    c.max_tex_size = c.max_cube_size = kMaxDim, c.max_tex3d_size = 2048, c.max_layers = 2048;
    c.max_fs_units = c.max_vs_units = pipe::kMaxUnits, c.max_targets = pipe::kMaxTargets;
    c.max_attribs = pipe::kMaxAttribs, c.max_varyings = 32, c.max_cbuf_vec4s = 4096;
    c.max_vs_insts = c.max_fs_insts = c.max_temps = 0;
    c.max_point_size = c.max_line_width = fm::bits(kMaxWide);
    c.point_size_gran = c.line_width_gran = fm::bits(0.125f); // continuous coverage; a conservative step
    c.sample_counts = 1 | 2 | 4 | 8 | 16;
    c.max_texel_buffer = 1u << 27; // byte offsets of 16-byte texels stay below 2^31
    c.max_cs_threads = 1024, c.max_cs_size_x = c.max_cs_size_y = 1024, c.max_cs_size_z = 64;
    c.max_cs_shared = 32768, c.max_cs_storage_bufs = pipe::kMaxStorageBufs, c.max_cs_images = pipe::kMaxImages;
    c.max_gfx_storage_bufs = pipe::kMaxGfxStorageBufs, c.max_gfx_images = pipe::kMaxGfxImages;
    c.max_storage_range = 1u << 31; // 32-bit byte addresses of the interpreter
}

// Every texture format samples with filtering, the screen formats too; uncompressed ones render, blend unless integer,
// and serve as texel buffers; the shared exponent format only samples
uint32_t sw_pipe_fmt_caps(abi::PipeFmt f) {
    if (f == abi::PipeFmt::kS8Uint) return abi::kFmtCapTexture; // sw_tex fetch_stencil
    uint32_t c = pipe::fmt_is_vertex(f) ? abi::kFmtCapVertex : 0u;
    if (!pipe::fmt_is_texture(f)) return pipe::fmt_is_texel(f) ? c | abi::kFmtCapTexBuffer : c;
    const pipe::FmtInfo& i = pipe::fmt_info(f);
    c |= abi::kFmtCapFilter | (pipe::fmt_texture_by_caps(f) ? abi::kFmtCapTexture : 0u);
    if (i.compressed || f == abi::PipeFmt::kR9G9B9E5Float) return c;
    c |= abi::kFmtCapRender | abi::kFmtCapMultisample;
    if (i.kind != pipe::kDepth) c |= abi::kFmtCapTexBuffer | (pipe::fmt_is_integer(f) ? 0u : abi::kFmtCapBlend);
    return c;
}

pipe::Shader* sw_shader_create(const shader::Module& ir) {
    Shader* s = static_cast<Shader*>(usr::malloc(sizeof(Shader)));
    if (!s) return nullptr;
    s->prog = ip::create(ir);
    if (!s->prog) {
        usr::free(s);
        return nullptr;
    }
    return reinterpret_cast<pipe::Shader*>(s);
}

const shader::interp::Program* sw_shader_program(const pipe::Shader* sh) {
    return sh ? reinterpret_cast<const Shader*>(sh)->prog : nullptr;
}

void sw_shader_destroy(pipe::Shader* sh) {
    Shader* s = reinterpret_cast<Shader*>(sh);
    if (!s) return;
    ip::destroy(s->prog);
    usr::free(s);
}

namespace {

Ctx* g_sw_ctx = nullptr;
Ctx* sw_ctx() {
    if (!g_sw_ctx) g_sw_ctx = gpu::make<Ctx>();
    else g_sw_ctx->reset_for_draw();
    return g_sw_ctx;
}

bool draw_pass(uint8_t* vram, uint64_t vram_size, const pipe::State& st, const pipe::Draw& draw, uint64_t* samples,
               pipe::PrimCount* prims, uint64_t* fs_count, uint32_t sample, uint32_t n, void (*progress)()) {
    Ctx* c = sw_ctx();
    if (!c) return false;
    c->progress = progress;
    c->raster_pixels = 0;
    c->samples = samples, c->prims = prims, c->fs_count = fs_count, c->sample = sample, c->nsamples = n;
    c->ms = n > 1 && (st.rs.flags & abi::kPipeRsMultisample);
    if (c->ms) c->msx = pipe::sample_positions(n)[sample][0] - 0.5f, c->msy = pipe::sample_positions(n)[sample][1] - 0.5f;
    if (st.ms.alpha_to_coverage) c->ms_alpha = (static_cast<float>(sample) + 0.5f) / static_cast<float>(n);
    return c->setup(vram, vram_size, st, draw);
}

} // namespace

bool prepare_geometry(uint8_t* vram, uint64_t vram_size, const pipe::State& st, const pipe::Draw& draw, GeomBatch& batch,
                      bool use_sw_shaders) {
    if (!draw.count || !draw.instances) return true;
    Ctx* c = sw_ctx();
    if (!c) return false;
    c->geom = &batch;
    c->prims = &batch.stats;
    batch.verts.clear();
    batch.spans.clear();
    batch.stats = {};
    if (use_sw_shaders) {
        const bool ok = c->setup(vram, vram_size, st, draw) && !c->batch_failed && !batch.verts.failed() && !batch.spans.failed();
        return ok;
    }
    pipe::State s = st;
    s.vs = s.fs = s.gs = s.tcs = s.tes = nullptr; // compile from IR modules
    const bool ok = c->setup(vram, vram_size, s, draw) && !c->batch_failed && !batch.verts.failed() && !batch.spans.failed();
    return ok;
}

uint8_t batch_kinds(const pipe::State& st, const pipe::Draw& draw) {
    const PipePrim p = draw.prim;
    const abi::PipeCull cull = st.rs.cull;
    auto kind = [](PipePolyMode m) -> uint8_t { return m == PipePolyMode::kFill ? kBatchTris : m == PipePolyMode::kLine ? kBatchLines : kBatchPoints; };
    uint8_t kinds = p == PipePrim::kPoints ? kBatchPoints : p <= PipePrim::kLineStrip ? kBatchLines : 0;
    if (p >= PipePrim::kTriangles && p <= PipePrim::kPolygon) {
        if (cull != abi::PipeCull::kFront && cull != abi::PipeCull::kFrontAndBack) kinds |= kind(st.rs.poly_front);
        if (cull != abi::PipeCull::kBack && cull != abi::PipeCull::kFrontAndBack) kinds |= kind(st.rs.poly_back);
    }
    return kinds;
}

bool can_prepare_triangles(const pipe::State& st, const pipe::Draw& draw, bool hw_bias, bool prims) {
    if (prims) {
        // The smooth line coverage restarts at each segment: no stipple counter across segments
        const uint32_t f = st.rs.flags;
        const bool aa_stipple = (f & abi::kPipeRsLineSmooth) && (f & abi::kPipeRsLineStipple) && draw.prim != PipePrim::kLines;
        return st.vs && st.fs && !st.gs && !st.gs_ir && !st.tcs && !st.tcs_ir && !st.tes && !st.tes_ir && !st.so.nbuf &&
               st.views == 1 && draw.prim <= PipePrim::kPolygon && !aa_stipple &&
               !(f & (abi::kPipeRsDiscard | abi::kPipeRsDepthClamp)) && pipe::target_samples(st) == 1 && (st.ms.mask & 1) &&
               !st.ms.alpha_to_coverage && !st.ms.alpha_to_one && !ip::info(sw_shader_program(st.vs)).stores &&
               !ip::info(sw_shader_program(st.fs)).stores;
    }
    // A declined batch can be run by the interpreter. Exclude side effects,
    // queries and all paths that can generate lines or points before shading.
    if (!st.vs || !st.fs || st.gs || st.gs_ir || st.tcs || st.tcs_ir || st.tes || st.tes_ir ||
        st.so.nbuf || st.views != 1 ||
        draw.prim < PipePrim::kTriangles || draw.prim > PipePrim::kPolygon ||
        st.rs.poly_front != PipePolyMode::kFill || st.rs.poly_back != PipePolyMode::kFill ||
        st.rs.flags & (abi::kPipeRsDiscard | abi::kPipeRsPolyStipple | abi::kPipeRsDepthClamp |
                       (hw_bias ? 0u : abi::kPipeRsOffsetFill)) ||
        pipe::target_samples(st) != 1 || !(st.ms.mask & 1) || st.ms.alpha_to_coverage || st.ms.alpha_to_one ||
        ip::info(sw_shader_program(st.vs)).stores || ip::info(sw_shader_program(st.fs)).stores) return false;
    return true;
}

bool prepare_triangles(const pipe::State& st, const pipe::Draw& draw, RasterBatch& batch, bool hw_bias) {
    if (!can_prepare_triangles(st, draw, hw_bias, batch.prims)) return false;
    Ctx* c = sw_ctx();
    if (!c) return false;
    c->batch = &batch;
    c->bias_hw = hw_bias;
    batch.kinds = 0, batch.offset_baked = false;
    batch.vertices.clear();
    batch.extra.clear();
    return c->setup(nullptr, UINT64_MAX, st, draw) && !c->batch_failed && !batch.vertices.failed();
}

bool sw_pipe_draw(uint8_t* vram, uint64_t vram_size, const pipe::State& st, const pipe::Draw& draw, uint64_t* samples,
                  pipe::PrimCount* prims, void (*progress)()) {
    if (!draw.count || !draw.instances) return true;
    const uint32_t n = pipe::target_samples(st);
    const uint32_t all = n < 32 ? (1u << n) - 1 : ~0u, mask = st.ms.mask & all;
    uint64_t* fs_count = prims ? &prims->stat(abi::PipeQueryType::kFsInvocations) : nullptr;
    if (n == 1 && mask && !st.ms.alpha_to_coverage) return draw_pass(vram, vram_size, st, draw, samples, prims, fs_count, 0, 1, progress);
    // One pass per sample: fragments are shaded at its position
    pipe::State* s = gpu::make<pipe::State>();
    if (!s) return false;
    *s = st;
    bool ok = true;
    for (uint32_t i = 0; i < n && ok; ++i) {
        for (uint32_t k = 0; k < st.ncolor; ++k) s->color[k] = pipe::sample_plane(st.color[k], i);
        s->zs = pipe::sample_plane(st.zs, i);
        s->stencil = pipe::sample_plane(st.stencil, i);
        if (!(mask >> i & 1)) s->rs.flags |= abi::kPipeRsDiscard;
        else s->rs.flags = st.rs.flags;
        ok = draw_pass(vram, vram_size, *s, draw, samples, i ? nullptr : prims, fs_count, i, n, progress);
        s->so.nbuf = 0; // vertices are captured once
    }
    gpu::destroy(s);
    return ok;
}

} // namespace gpu::sw
