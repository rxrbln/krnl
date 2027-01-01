// Software execution of the programmable pipeline: vertex, tessellation, geometry, assembly, clipping
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/util/sw_pipe_priv.h"
#include "core/util/sw_pipe_rast_jit.h"

namespace gpu::sw::detail {

// ---------------------------------------------------------------------------------------------
// Vertex processing

float Ctx::dist(const Vtx* v, uint32_t p) const {
    const float x = v->clip[0], y = v->clip[1], z = v->clip[2], w = v->clip[3];
    const View& a = views[v->view];
    switch (p) {
    case 0: return x - a.gxlo * w;
    case 1: return a.gxhi * w - x;
    case 2: return y - a.gylo * w;
    case 3: return a.gyhi * w - y;
    case 4: return half_z ? z : z + w;
    case 5: return w - z;
    case 6: return w - kWMin;
    default: return attr(v)[cd_off + p - kPlaneUser];
    }
}

uint64_t Ctx::outcode(const Vtx* v) const {
    for (int c = 0; c < 4; ++c)
        if (!fm::isfinite(v->clip[c])) return kCodeKilled;
    // Constant plane indices let the compiler fold the switch in dist().
    // Preserve its comparisons, including unordered distances.
    if (plane_mask == 0x7f) {
        auto outside = [&](unsigned p) { return uint64_t(!(dist(v, p) >= 0.0f)) << p; };
        return outside(0) | outside(1) | outside(2) | outside(3) | outside(4) | outside(5) | outside(6);
    }
    uint64_t code = 0;
    for (uint32_t p = 0; p < kPlaneUser + ncd; ++p)
        if ((plane_mask >> p & 1) && !(dist(v, p) >= 0.0f)) code |= 1ull << p;
    return code;
}

// GL clips lines to the view volume, not to the guard band of the triangles (GL 4.6 section 13.7)
float Ctx::line_dist(const Vtx* v, uint32_t p) const {
    const float x = v->clip[0], y = v->clip[1], w = v->clip[3];
    switch (p) {
    case 0: return x + w;
    case 1: return w - x;
    case 2: return y + w;
    case 3: return w - y;
    default: return dist(v, p);
    }
}

uint64_t Ctx::line_code(const Vtx* v) const {
    uint64_t code = v->code & ~0xfull;
    if (code & kCodeKilled) return code;
    for (uint32_t p = 0; p < 4; ++p)
        if (!(line_dist(v, p) >= 0.0f)) code |= 1ull << p;
    return code;
}

void Ctx::to_window(Vtx* v) const {
    const float iw = 1.0f / v->clip[3];
    const View& a = views[v->view];
    v->win[0] = fm::clamp(gr::window(v->clip[0], iw, a.sx, a.cx - msx), -kCoordClamp, kCoordClamp);
    v->win[1] = fm::clamp(gr::window(v->clip[1], iw, a.sy, a.cy - msy), -kCoordClamp, kCoordClamp);
    v->win[2] = gr::window(v->clip[2], iw, a.sz, a.cz);
    v->win[3] = iw;
}

void Ctx::shade(const int32_t* slots, const uint32_t* vids, uint32_t n) {
    const pipe::EdgeFlags& ef = st->edge;
    for (uint32_t l = 0; l < n; ++l) {
        uint32_t e = 1;
        if (ef.on) {
            const uint64_t off = uint64_t{vids[l]} * ef.stride;
            e = ef.mem.vram < vram_size && off < ef.mem.size && off < vram_size - ef.mem.vram ? *mem_at(vram, ef.mem.vram + off) != 0 : 1;
        }
        vtx(slots[l])->edge = e;
    }
    for (const VsIn& in : vins) {
        ip::Reg* const r = vm.in(in.reg);
        if (in.kind == kInFetch && !in.divisor && in.base) {
            if (jit_rop::VFetchFn vfn = jit_rop::lookup_vfetch(in.fmt)) {
                jit_rop::VFetchArgs va{in.base, in.size, vids, in.offset, in.stride, n, r};
                vfn(&va);
                continue;
            }
        }
        for (uint32_t l = 0; l < n; ++l) {
            uint32_t v[4];
            switch (in.kind) {
            case kInFetch: {
                const uint32_t elem = in.divisor ? draw.base_instance + instance / in.divisor : vids[l];
                const uint64_t off = in.offset + uint64_t{elem} * in.stride, bytes = pipe::fmt_info(in.fmt).bytes;
                fetch_attr(in.fmt, in.base && off <= in.size && bytes <= in.size - off ? in.base + off : nullptr, v);
                break;
            }
            case kInVertexId: v[0] = v[1] = v[2] = v[3] = vids[l]; break;
            case kInInstanceId: v[0] = v[1] = v[2] = v[3] = instance; break;
            default: v[0] = in.value[0], v[1] = in.value[1], v[2] = in.value[2], v[3] = in.value[3]; break;
            }
            for (int c = 0; c < 4; ++c) r[l / ip::kLanes].v[c][l % ip::kLanes] = v[c];
        }
    }
    const uint32_t alive = vm.run((1u << n) - 1, false);
    for (uint32_t l = 0; l < n; ++l) {
        Vtx* v = vtx(slots[l]);
        if (tep || gsp) hand_over(vm, tep ? tins : gins, l, v, alive >> l & 1);
        else store_vertex(vm, l, v, alive >> l & 1);
    }
}

// The outputs of lane l that the next shader takes, in the order of its inputs
void Ctx::hand_over(ip::Machine& m, const Vec<uint32_t>& regs, uint32_t l, Vtx* v, bool alive) {
    v->code = alive ? 0 : kCodeKilled;
    uint32_t* at = reinterpret_cast<uint32_t*>(attr(v));
    for (uint32_t r : regs)
        for (uint32_t c = 0; c < 4; ++c) *at++ = r == kNone ? 0u : m.out(r, l / ip::kLanes)->v[c][l % ip::kLanes];
}

// The outputs of a lane as a vertex for clipping, rasterization and capture
void Ctx::store_vertex(ip::Machine& m, uint32_t lane, Vtx* v, bool alive) {
    const uint32_t g = lane / ip::kLanes, l = lane % ip::kLanes;
    float* at = attr(v);
    for (uint32_t k = 0; k < ncd + ncull; ++k) at[cd_off + k] = 0.0f;
    v->clip[0] = v->clip[1] = v->clip[2] = v->clip[3] = 0.0f;
    v->psize = point_size, v->layer = v->view = 0;
    for (const VsOut& o : vouts) {
        const ip::Reg& r = *m.out(o.reg, g);
        if (o.kind == kOutPos) {
            for (int c = 0; c < 4; ++c) v->clip[c] = f(r.v[c][l]);
        } else if (o.kind == kOutVec) {
            for (unsigned c = 0; c < 4; ++c) __builtin_memcpy(at + o.dst[0] + c, &r.v[c][l], 4);
        } else if (o.kind == kOutPsize) {
            v->psize = fm::clamp(f(r.v[0][l]), 1.0f, kMaxWide);
        } else if (o.kind == kOutLayer) {
            v->layer = r.v[0][l];
        } else if (o.kind == kOutView) {
            v->view = view_of(r.v[0][l]);
        } else {
            for (int c = 0; c < 4; ++c)
                if (o.dst[c] != kNone) __builtin_memcpy(at + o.dst[c], &r.v[c][l], 4); // raw bits: flat integers
        }
    }
    uint32_t w = cap_off;
    for (const Capture& c : caps)
        for (uint32_t k = 0; k < c.d.count; ++k, ++w) {
            const uint32_t bits = c.reg == kNone ? 0u : m.out(c.reg, g)->v[c.d.first + k][l];
            __builtin_memcpy(at + w, &bits, 4);
        }
    v->code = alive ? outcode(v) : kCodeKilled;
    if (!(v->code & (kCodeKilled | 1ull << kPlaneW))) to_window(v);
}

// ---------------------------------------------------------------------------------------------
// Tessellation, one patch at a time

// Runs the control shader on the open patch, four invocations together, those of a patch up to each barrier in turn
bool Ctx::control() {
    const ip::Info& ci = ip::info(tcp);
    const uint32_t nv = st->patch_vertices;
    for (uint32_t& w : pmem) w = 0;
    for (uint32_t i = 0; i < ci.inputs; ++i) {
        const Sem sem = ip::input(tcp, i).sem;
        for (uint32_t k = 0; k < (shader::prim_input(sem) ? 1 : nv); ++k) {
            const uint32_t* at = reinterpret_cast<const uint32_t*>(attr(vtx(patch[k]))) + 4 * i;
            for (uint32_t c = 0; c < 4; ++c)
                for (uint32_t l = 0; l < ip::kLanes; ++l)
                    tcm.in(i, k)->v[c][l] = sem == Sem::kPrimitiveId ? prim_id : sem == Sem::kPatchVertices ? nv : at[c];
        }
    }
    const uint32_t groups = (ci.patch_vertices + ip::kLanes - 1) / ip::kLanes;
    auto enter = [&](uint32_t g) {
        uint32_t id[ip::kLanes], lanes = 0;
        for (uint32_t l = 0; l < ip::kLanes; ++l) id[l] = g * ip::kLanes + l, lanes |= uint32_t{id[l] < ci.patch_vertices} << l;
        tcm.set_patch(pmem.data(), id, ip::kLanes);
        for (uint32_t i = 0; i < ci.inputs; ++i)
            if (ip::input(tcp, i).sem == Sem::kInvocationId)
                for (uint32_t l = 0; l < ip::kLanes; ++l) tcm.in(i)->v[0][l] = id[l];
        return lanes;
    };
    if (!ci.barrier || groups == 1) {
        for (uint32_t g = 0; g < groups; ++g) tcm.run(enter(g), false);
        return true;
    }
    while (tctx.size() < groups) {
        ip::Machine::Context* c = gpu::make<ip::Machine::Context>();
        if (!c || !tctx.push(c)) return gpu::destroy(c), false;
    }
    for (uint32_t g = 0; g < groups; ++g) {
        tcm.start(enter(g), false, true);
        if (!tcm.fork(*tctx[g])) return false;
    }
    for (bool more = true; more;) {
        more = false;
        for (uint32_t g = 0; g < groups; ++g) {
            tcm.swap(*tctx[g]);
            (void)enter(g);
            more |= !tcm.resume();
            tcm.swap(*tctx[g]);
        }
    }
    return true;
}

void Ctx::patch_prims() {
    for (uint32_t k = 0; k < st->patch_vertices; ++k)
        if (vtx(patch[k])->code & kCodeKilled) return;
    stat(abi::PipeQueryType::kTcsPatches);
    if (!control()) return;
    const ip::Info &ci = ip::info(tcp), &ei = ip::info(tep);
    float outer[4] = {}, inner[2] = {};
    const uint32_t oo = ip::find_output(tcp, Sem::kTessOuter, 0), oi = ip::find_output(tcp, Sem::kTessInner, 0);
    for (uint32_t c = 0; c < 4 && oo != kNone; ++c) outer[c] = f(pmem[ip::patch_word(ci, 0, oo, c)]);
    for (uint32_t c = 0; c < 2 && oi != kNone; ++c) inner[c] = f(pmem[ip::patch_word(ci, 0, oi, c)]);
    if (!tess::tessellate(ei.domain, ei.spacing, ei.ccw, ei.point_mode, outer, inner, tess) || tess.points.empty()) return;
    const uint32_t n = static_cast<uint32_t>(tess.points.size()), ni = static_cast<uint32_t>(tess.index.size());
    stat(abi::PipeQueryType::kTesInvocations, n);
    if (const size_t words = (size_t{kTessBase} + n) * vstride; words > vbuf.size() && !vbuf.resize(words)) return;

    for (const Link& k : tlink)
        for (uint32_t v = 0; v < (k.patch ? 1 : ei.vertices); ++v)
            for (uint32_t c = 0; c < 4; ++c) {
                const uint32_t w = k.out == kNone || v >= ci.patch_vertices ? 0 : pmem[ip::patch_word(ci, v, k.out, c)];
                for (uint32_t l = 0; l < ip::kLanes; ++l) tem.in(k.in, v)->v[c][l] = w;
            }
    uint32_t coord = kNone;
    for (uint32_t i = 0; i < ei.inputs; ++i) {
        const Sem sem = ip::input(tep, i).sem;
        if (sem == Sem::kTessCoord) coord = i;
        if (sem == Sem::kPrimitiveId || sem == Sem::kPatchVertices)
            for (uint32_t& w : tem.in(i)->v[0]) w = sem == Sem::kPrimitiveId ? prim_id : ci.patch_vertices;
    }
    for (uint32_t i = 0; i < n; i += ip::kLanes) {
        // Large patches can spend the whole reply interval evaluating
        // vertices before enough pixels reach the raster progress hook.
        if (progress && !(i % 256)) progress();
        const uint32_t m = n - i < ip::kLanes ? n - i : ip::kLanes;
        for (uint32_t l = 0; l < m && coord != kNone; ++l) {
            const tess::Point& p = tess.points[i + l];
            ip::Reg& r = *tem.in(coord);
            r.v[0][l] = u(p.u), r.v[1][l] = u(p.v);
            r.v[2][l] = u(ei.domain == shader::Domain::kTriangles ? 1.0f - p.u - p.v : 0.0f);
        }
        const uint32_t alive = tem.run((1u << m) - 1, false);
        for (uint32_t l = 0; l < m; ++l) {
            Vtx* v = vtx(static_cast<int32_t>(kTessBase + i + l));
            v->edge = 1;
            if (gsp) hand_over(tem, gins, l, v, alive >> l & 1);
            else store_vertex(tem, l, v, alive >> l & 1);
        }
    }
    auto slot = [&](uint32_t i) { return static_cast<int32_t>(kTessBase + tess.index[i]); };
    for (uint32_t i = 0; i < ni;) {
        stip = 0;
        if (ei.point_mode) point_prim(slot(i)), ++i;
        else if (ei.domain == shader::Domain::kIsolines) line_prim(slot(i), slot(i + 1)), i += 2;
        else tri(slot(i), slot(i + 1), slot(i + 2)), i += 3;
    }
}

// ---------------------------------------------------------------------------------------------
// Geometry shader, one input primitive at a time

void Ctx::geometry(const int32_t* slots, uint32_t n) {
    const uint32_t nin = ip::info(gsp).inputs, nv = ip::info(gsp).vertices;
    if (n != nv) return;
    for (uint32_t k = 0; k < n; ++k) {
        const Vtx* v = vtx(slots[k]);
        if (v->code & kCodeKilled) return;
        const uint32_t* at = reinterpret_cast<const uint32_t*>(attr(v));
        for (uint32_t i = 0; i < nin; ++i)
            for (uint32_t c = 0; c < 4; ++c) gm.in(i, k)->v[c][0] = i == gprim_in ? prim_id : at[4 * i + c];
    }
    in_gs = true;
    stat(abi::PipeQueryType::kGsInvocations, ip::info(gsp).gs_invocations);
    for (uint32_t i = 0; i < ip::info(gsp).gs_invocations; ++i) {
        if (ginv_in != kNone) gm.in(ginv_in, 0)->v[0][0] = i;
        gcount = gn = 0;
        gm.run(1, false);
    }
    in_gs = false;
}

void Ctx::emit(bool end, uint32_t stream) {
    if (end) {
        gn = 0;
        return;
    }
    const ip::Info& gi = ip::info(gsp);
    if (gcount >= gi.gs_max_vertices) return;
    ++gcount;
    const int32_t s = static_cast<int32_t>(kGsBase + gnext);
    gnext = (gnext + 1) % kGsRing;
    store_vertex(gm, 0, vtx(s), true);
    vtx(s)->edge = 1;
    if (stream) return void(capture(&s, 1, stream)); // points that are not rasterized
    if (!gn) stip = 0;
    if (gi.gs_out == shader::GsPrim::kPoints || gn >= (gi.gs_out == shader::GsPrim::kLines ? 1u : 2u)) stat(abi::PipeQueryType::kGsPrims);
    if (gi.gs_out == shader::GsPrim::kPoints) point_prim(s);
    else if (gi.gs_out == shader::GsPrim::kLines) gn ? line_prim(gb, s) : void();
    else if (gn >= 2) !(gn & 1) ? tri(ga, gb, s) : flat_first ? tri(ga, s, gb) : tri(gb, ga, s);
    ga = gb, gb = s;
    ++gn;
}

// Selects the layer the following primitive is drawn to; false if the targets have no such layer
bool Ctx::to_layer(uint32_t l) {
    if (l == cur_layer) return true;
    if (l >= layers) return layers == 1;
    cur_layer = l;
    for (uint32_t i = 0; i < nrt; ++i) rt[i].base = rt[i].base0 + l * rt[i].layer_stride;
    if (ds_on) {
        ds.z.base = ds.z.base0 + l * ds.z.layer_stride;
        if (ds.separate.base0) ds.separate.base = ds.separate.base0 + l * ds.separate.layer_stride;
    }
    return true;
}

// Layer and viewport of a primitive are those of its provoking vertex: the others move there, as copies
bool Ctx::select(const Vtx* prov, Vtx** v, uint32_t n) {
    scratch_used = 0, cur_view = prov->view;
    for (uint32_t i = 0; i < n; ++i) {
        if (v[i]->view == cur_view || (v[i]->code & kCodeKilled)) continue;
        Vtx* c = new_vtx();
        if (!c) return false;
        __builtin_memcpy(c, v[i], size_t(vstride) * 4);
        c->view = cur_view, c->code = outcode(c);
        if (!(c->code & (kCodeKilled | 1ull << kPlaneW))) to_window(c);
        v[i] = c;
    }
    return views[cur_view].on && to_layer(prov->layer);
}

// ---------------------------------------------------------------------------------------------
// Primitive assembly across vertex batches

void Ctx::restart() {
    if (draw.prim == PipePrim::kLineLoop && an >= 2) line_prim(ab, af), prim_done();
    if (draw.prim == PipePrim::kPolygon && an >= 3) prim_done();
    if (draw.prim == PipePrim::kTriangleStripAdj && an >= 6) strip_adj(an / 2 - 3, true);
    an = 0, aa = ab = af = -1, stip = 0;
}

// Triangle i of a strip with adjacency (GL 3.2 table 2.4); hist ends with vertex an, counted from 1 as there
void Ctx::strip_adj(uint32_t i, bool last) {
    const uint32_t b = 2 * i, lo = an - kHistory; // hist[0] is vertex lo + 1
    auto v = [&](uint32_t k) { return hist[k - lo - 1]; };
    int32_t s[6] = {v(b + 1), 0, v(b + 3), 0, v(b + 5), 0};
    const int32_t before = i ? v(b - 1) : v(2), side = v(b + 4), after = v(last ? b + 6 : b + 7);
    if (!(i & 1)) s[1] = before, s[3] = after, s[5] = side;
    else s[0] = v(b + 3), s[2] = v(b + 1), s[1] = before, s[3] = side, s[5] = after;
    if (gsp) geometry(s, 6);
    else (i & 1) && flat_first ? tri(s[2], s[4], s[0]) : tri(s[0], s[2], s[4]);
    prim_done();
}

void Ctx::put_adj(int32_t s) {
    for (uint32_t k = 0; k + 1 < kHistory; ++k) hist[k] = hist[k + 1];
    hist[kHistory - 1] = s;
    ++an;
    const int32_t *l4 = hist + kHistory - 4, *l6 = hist + kHistory - 6;
    switch (draw.prim) {
    case PipePrim::kLinesAdj:
    case PipePrim::kLineStripAdj:
        if (draw.prim == PipePrim::kLinesAdj ? an % 4 != 0 : an < 4) return;
        if (draw.prim == PipePrim::kLinesAdj) stip = 0;
        if (gsp) geometry(l4, 4);
        else line_prim(l4[1], l4[2]);
        break;
    case PipePrim::kTrianglesAdj:
        if (an % 6) return;
        if (gsp) geometry(l6, 6);
        else tri(l6[0], l6[2], l6[4]);
        break;
    default:
        if (an >= 8 && !(an & 1)) strip_adj((an - 8) / 2, false);
        return;
    }
    prim_done();
}

// last: s ends the primitive (draw end or restart next), closing a polygon
void Ctx::put(int32_t s, bool last) {
    bool done = false;
    switch (draw.prim) {
    case PipePrim::kPoints: point_prim(s), done = true; break;
    case PipePrim::kLines:
        if ((done = an & 1)) stip = 0, line_prim(ab, s);
        break;
    case PipePrim::kLineStrip:
        if ((done = an)) line_prim(ab, s);
        break;
    case PipePrim::kLineLoop:
        if (!an) af = s;
        else line_prim(ab, s), done = true;
        break;
    case PipePrim::kTriangles:
        if (an % 3 == 0) aa = s;
        else if (an % 3 == 2) tri(aa, ab, s, edge_bits(aa, ab, s, 7)), done = true;
        break;
    case PipePrim::kTriangleStrip:
        if ((done = an >= 2)) {
            if (!((an - 2) & 1)) tri(aa, ab, s);
            else if (flat_first) tri(aa, s, ab);
            else tri(ab, aa, s);
        }
        aa = ab;
        break;
    case PipePrim::kTriangleFan:
        if (!an) af = s;
        else if ((done = an >= 2)) flat_first ? tri(ab, s, af) : tri(af, ab, s);
        break;
    // Split along a diagonal through the provoking vertex, the quad's first or last (GL 3.2 table 2.12), which leads
    // each triangle with the first vertex convention; the diagonal is no boundary edge
    case PipePrim::kQuads:
        if (an % 4 == 0) af = s;
        else if (an % 4 == 1) aa = s;
        else if ((done = an % 4 == 3) && split_polys && flat_first)
            tri(af, aa, ab, edge_bits(af, aa, ab, 3)), tri(af, ab, s, edge_bits(af, ab, s, 6));
        else if (done && split_polys) tri(af, aa, s, edge_bits(af, aa, s, 5)), tri(aa, ab, s, edge_bits(aa, ab, s, 3));
        else if (done) quad(af, aa, ab, s, false);
        break;
    case PipePrim::kQuadStrip:
        if ((done = an >= 3 && (an & 1)) && split_polys) tri(af, aa, s, 3), flat_first ? tri(af, s, ab, 6) : tri(ab, af, s, 5);
        else if (done) quad(af, aa, s, ab, true);
        af = aa, aa = ab;
        break;
    case PipePrim::kPolygon:
        if (!split_polys) {
            polygon_vertex(s, last);
            if (!an) af = s;
            break;
        }
        if (!an) af = s;
        else if (an >= 2) tri(af, ab, s, edge_bits(af, ab, s, (an == 2 ? 1 : 0) | 2 | (last ? 4 : 0)), vtx(af));
        break;
    case PipePrim::kPatches:
        patch[an % st->patch_vertices] = s;
        if ((done = (an + 1) % st->patch_vertices == 0)) patch_prims();
        break;
    default: return put_adj(s);
    }
    if (done) prim_done();
    ab = s;
    ++an;
}

// A quad (GL 4.6 compatibility section 10.1.14) or a quad of a strip (section 10.1.13) as one polygon of corners
// q0 to q3 in order around it: captured as the two triangles of the provoking vertex's diagonal, the fan of the fill
// along it (GL 3.2 table 2.12)
void Ctx::quad(int32_t q0, int32_t q1, int32_t q2, int32_t q3, bool strip) {
    const int32_t t0[3] = {q0, q1, strip ? q2 : flat_first ? q2 : q3}, t1[3] = {strip ? (flat_first ? q0 : q3) : flat_first ? q0 : q1,
                                                                          strip ? (flat_first ? q2 : q0) : q2, strip ? (flat_first ? q3 : q2) : q3};
    const bool r0 = capture(t0, 3), r1 = capture(t1, 3);
    stat(abi::PipeQueryType::kClipInvocations, 2);
    if (!r0 || !r1) return;
    Vtx* v[4] = {vtx(q0), vtx(q1), vtx(q2), vtx(q3)};
    const uint8_t ef[4] = {uint8_t(strip || v[0]->edge), uint8_t(strip || v[1]->edge), uint8_t(strip || v[2]->edge), uint8_t(strip || v[3]->edge)};
    face(v, ef, 4, flat_first ? v[0] : strip ? v[2] : v[3], strip || flat_first ? 0 : 1, 2);
}

// A vertex of a polygon primitive (section 10.1.15), kept until its last one: captured as the triangles of a fan from
// the first vertex, drawn as one polygon
void Ctx::polygon_vertex(int32_t s, bool last) {
    if (!an) pcount = 0;
    if (pbuf.size() < size_t(pcount + 1) * vstride && !pbuf.resize(size_t(pcount + 1) * vstride * 2)) return;
    __builtin_memcpy(pbuf.data() + size_t(pcount) * vstride, vtx(s), size_t(vstride) * 4);
    ++pcount;
    if (an >= 2) {
        const int32_t t[3] = {af, ab, s};
        capture(t, 3);
        stat(abi::PipeQueryType::kClipInvocations);
    }
    if (!last || pcount < 3 || !raster_on) return;
    if (!pvtx.resize(pcount) || !pedge.resize(pcount)) return;
    for (uint32_t i = 0; i < pcount; ++i) {
        pvtx[i] = reinterpret_cast<Vtx*>(pbuf.data() + size_t(i) * vstride);
        pedge[i] = static_cast<uint8_t>(pvtx[i]->edge);
    }
    face(pvtx.data(), pedge.data(), pcount, pvtx[0], 0, pcount - 2);
}

// Moves vertices still referenced by the assembler into the carry slots of the next batch.
void Ctx::carry() {
    int32_t* refs[kCarry] = {&af, &aa, &ab};
    for (uint32_t k = 0; k < kHistory; ++k) refs[3 + k] = &hist[k];
    for (uint32_t k = 0; k < shader::kMaxPatchVertices; ++k) refs[3 + kHistory + k] = &patch[k];
    const int32_t stage = kCarry + kBatch;
    for (int32_t i = 0; i < int32_t{kCarry}; ++i)
        if (*refs[i] >= 0) __builtin_memcpy(vtx(stage + i), vtx(*refs[i]), size_t(vstride) * 4);
    for (int32_t i = 0; i < int32_t{kCarry}; ++i)
        if (*refs[i] >= 0) {
            __builtin_memcpy(vtx(i), vtx(stage + i), size_t(vstride) * 4);
            *refs[i] = i;
        }
}

void Ctx::run() {
    const pipe::IndexBuffer& ib = st->ib;
    // filled, the triangles give the polygon's pixels; interpolation inside a polygon is left open (GL 4.6 14.6.1)
    split_polys = geom || gsp || (st->rs.poly_front == PipePolyMode::kFill && st->rs.poly_back == PipePolyMode::kFill);
    const uint32_t ibytes = ib.index_bytes;
    const bool indexed = draw.indexed && (ibytes == 1 || ibytes == 2 || ibytes == 4);
    if (draw.indexed && !indexed) return;
    const uint8_t* ip = nullptr;
    uint64_t isize = 0;
    if (indexed && ib.mem.vram < vram_size) {
        ip = mem_at(vram, ib.mem.vram);
        isize = ib.mem.size < vram_size - ib.mem.vram ? ib.mem.size : vram_size - ib.mem.vram;
    }
    const uint32_t restart_idx = ib.restart_index; // compared as is: none of a narrower type equals a larger one (GL 4.6 section 10.3.6)
    // Hardware batches cannot have stream output, geometry stages or
    // queries. Keep complete triangle lists in groups of three so there
    // is no assembly history to preserve between vertex batches.
    const bool triangles = batch && draw.prim == PipePrim::kTriangles && (!indexed || !ib.restart) &&
                           split_polys && !ncull && layers == 1 && views[0].on;
    for (instance = 0; instance < draw.instances; ++instance) {
        an = 0, aa = ab = af = -1, prim_id = 0;
        for (int32_t& h : hist) h = -1;
        for (int32_t& h : patch) h = -1;
        for (uint32_t pos = 0; pos < draw.count;) {
            if (pos && !triangles) carry();
            const uint32_t limit = triangles ? kBatch - kBatch % 3 : kBatch;
            const uint32_t nb = draw.count - pos < limit ? draw.count - pos : limit;
            if (indexed && !++gen) {
                // Generation zero denotes unused slots, including at wrap.
                for (auto& entry : hash) entry.gen = 0;
                gen = 1;
            }
            int32_t next = kCarry, pslot[ip::kRunLanes];
            uint32_t pvid[ip::kRunLanes], np = 0;
            for (uint32_t e = 0; e < nb; ++e) {
                uint32_t vid;
                if (indexed) {
                    const uint64_t off = (uint64_t{draw.first} + pos + e) * ibytes;
                    uint32_t raw = 0;
                    if (ip && off + ibytes <= isize) raw = ibytes == 1 ? ip[off] : ibytes == 2 ? ld16(ip + off) : ld32(ip + off);
                    if (ib.restart && raw == restart_idx) {
                        eslot[e] = -1;
                        continue;
                    }
                    vid = raw + static_cast<uint32_t>(draw.base_vertex);
                    HashEnt* h = hash.data();
                    uint32_t k = (vid * 0x9e3779b1u) >> (32 - kHashBits);
                    while (h[k].gen == gen && h[k].key != vid) k = (k + 1) & ((1u << kHashBits) - 1);
                    if (h[k].gen == gen) {
                        eslot[e] = static_cast<int32_t>(h[k].slot);
                        continue;
                    }
                    h[k] = {vid, static_cast<uint32_t>(next), gen};
                } else {
                    vid = draw.first + pos + e;
                }
                stat(abi::PipeQueryType::kVsInvocations);
                eslot[e] = next;
                pslot[np] = next++, pvid[np] = vid;
                if (++np == ip::kRunLanes) shade(pslot, pvid, np), np = 0;
            }
            if (np) shade(pslot, pvid, np);
            if (triangles) {
                for (uint32_t e = 0; e + 2 < nb; e += 3) {
                    Vtx* v[] = {vtx(eslot[e]), vtx(eslot[e + 1]), vtx(eslot[e + 2])};
                    const Vtx* prov = v[flat_first ? 0 : 2];
                    const uint8_t edges[] = {1, 1, 1};
                    // Single-view filled triangles only need the general
                    // clipper when a vertex lies outside a clip plane.
                    if (v[0]->code | v[1]->code | v[2]->code) face(v, edges, 3, prov, 0, 1);
                    else polygon(v, edges, 3, prov);
                }
            } else for (uint32_t e = 0; e < nb; ++e) {
                if (eslot[e] < 0) {
                    restart();
                    continue;
                }
                stat(abi::PipeQueryType::kIaVertices);
                bool last = pos + e + 1 == draw.count;
                if (!last && e + 1 < nb) {
                    last = eslot[e + 1] < 0;
                } else if (!last && indexed && ib.restart) {
                    const uint64_t off = (uint64_t{draw.first} + pos + e + 1) * ibytes;
                    if (ip && off + ibytes <= isize)
                        last = (ibytes == 1 ? ip[off] : ibytes == 2 ? ld16(ip + off) : ld32(ip + off)) == restart_idx;
                }
                put(eslot[e], last);
            }
            pos += nb;
        }
        restart();
    }
}

// ---------------------------------------------------------------------------------------------
// Clipping

Vtx* Ctx::new_vtx() {
    if (scratch_used >= scratch_cap) return nullptr;
    return reinterpret_cast<Vtx*>(scratch.data() + size_t(scratch_used++) * vstride);
}

// Point on segment a (inside) -> b at clip-space parameter t; noperspective attributes use the
// matching screen-space parameter.
Vtx* Ctx::lerp_vtx(const Vtx* a, const Vtx* b, float t) {
    Vtx* n = new_vtx();
    if (!n) return nullptr;
    for (int c = 0; c < 4; ++c) n->clip[c] = gr::lerp(a->clip[c], b->clip[c], t);
    const float* aa_ = attr(a);
    const float* ba = attr(b);
    float* na = attr(n);
    for (uint32_t k = 0; k < n_lin; ++k) na[k] = gr::lerp(aa_[k], ba[k], t);
    if (n_np > n_lin) {
        const float us = gr::window_t(t, a->clip[3], b->clip[3]);
        for (uint32_t k = n_lin; k < n_np; ++k) na[k] = gr::lerp(aa_[k], ba[k], us);
    }
    __builtin_memcpy(na + n_np, aa_ + n_np, size_t(n_flat - n_np) * 4);
    for (uint32_t k = cd_off; k < nattr; ++k) na[k] = gr::lerp(aa_[k], ba[k], t);
    n->psize = a->psize, n->code = 0, n->view = a->view;
    return n;
}

// One Sutherland-Hodgman pass of a polygon against plane p of the guard band volume, or of the view volume (view), each
// edge interpolated from its inside end. Where the polygon leaves, the new vertex starts an edge along the plane, which
// is a boundary edge; where it enters, the rest of the cut edge keeps its flag (GL 4.6 compatibility section 13.7)
uint32_t Ctx::clip_poly(Vtx* const* in, const uint8_t* fin, uint32_t n, Vtx** out, uint8_t* fout, uint32_t p, bool view) {
    uint32_t m = 0;
    for (uint32_t i = 0; i < n; ++i) {
        Vtx* a = in[i];
        Vtx* b = in[(i + 1) % n];
        const float da = view ? line_dist(a, p) : dist(a, p), db = view ? line_dist(b, p) : dist(b, p);
        const bool ia = da >= 0.0f, ib_ = db >= 0.0f;
        if (ia) out[m] = a, fout[m++] = fin[i];
        if (ia != ib_) {
            Vtx* x = ia ? lerp_vtx(a, b, gr::clip_t(da, db)) : lerp_vtx(b, a, gr::clip_t(db, da));
            if (!x) return kNone;
            // near, far and the viewport's sides put the vertex exactly on their plane
            if (p == 4) x->clip[2] = half_z ? 0.0f : -x->clip[3];
            else if (p == 5) x->clip[2] = x->clip[3];
            else if (view && p < 4) x->clip[p >> 1] = p & 1 ? x->clip[3] : -x->clip[3];
            out[m] = x, fout[m++] = ia ? 1 : (fin[i] & 1);
        }
    }
    return m;
}

// edges: bit k set if the edge from vertex k to the next is a polygon boundary edge
// Writes the vertices of a primitive to the stream buffers if it fits in all of them; false without rasterization
bool Ctx::capture(const int32_t* slots, uint32_t n, uint32_t stream) {
    const pipe::StreamOut& so = st->so;
    auto* count = prims ? &prims->stream[stream] : nullptr;
    uint32_t& at = so_verts[stream];
    bool &full = so_full[stream], any = false;
    if (count) ++count->generated;
    for (uint32_t b = 0; b < so.nbuf; ++b) {
        if (so.buf[b].stream != stream) continue;
        any = true;
        full |= so.buf[b].mem.vram >= vram_size || so.buf[b].mem.size > vram_size - so.buf[b].mem.vram ||
                (uint64_t{at} + n) * so.buf[b].stride > so.buf[b].mem.size;
    }
    if (!any || full) return raster_on;
    if (count) ++count->written, count->vertices += n;
    for (uint32_t i = 0; i < n; ++i, ++at) {
        const float* src = attr(vtx(slots[i])) + cap_off;
        for (const Capture& c : caps) {
            const pipe::StreamBuffer& b = so.buf[c.d.buffer];
            if (b.stream == stream) __builtin_memcpy(mem_at(vram, b.mem.vram) + uint64_t{at} * b.stride + c.d.offset, src, c.d.count * 4u);
            src += c.d.count;
        }
    }
    return raster_on;
}

// Dropped by a cull distance negative or NaN at all its vertices
bool Ctx::culled(Vtx* const* v, uint32_t n) const {
    for (uint32_t k = 0; k < ncull; ++k) {
        bool all = true;
        for (uint32_t i = 0; i < n && all; ++i) all = !(attr(v[i])[cd_off + ncd + k] >= 0.0f);
        if (all) return true;
    }
    return false;
}

void Ctx::emit_geom(PipePrim prim, Vtx* const* v, uint32_t n) {
    if (batch_failed) return;
    const uint32_t stride = 4u + 4u * geom->nparams;
    const uint32_t cur_v = static_cast<uint32_t>(geom->verts.size() / stride);
    if (cur_v + n > geom->max_verts) { batch_failed = true; return; }
    const float size = prim == PipePrim::kPoints ? v[0]->psize : 0.0f;
    if (geom->spans.empty() || geom->spans.back().prim != prim || geom->spans.back().point_size != size ||
        geom->spans.back().layer != cur_layer || geom->spans.back().view != cur_view) {
        if (!geom->spans.push({prim, cur_layer, cur_view, cur_v, 0, size})) { batch_failed = true; return; }
    }
    for (uint32_t k = 0; k < n; ++k) {
        for (uint32_t c = 0; c < 4; ++c)
            if (!geom->verts.push(v[k]->clip[c])) { batch_failed = true; return; }
        const float* a = attr(v[k]);
        for (uint32_t p = 0; p < geom->nparams; ++p) {
            const uint32_t off = geom_off[p];
            for (uint32_t c = 0; c < 4; ++c) {
                const float val = off != kNone ? a[off + c] : (c == 3 ? 1.0f : 0.0f);
                if (!geom->verts.push(val)) { batch_failed = true; return; }
            }
        }
    }
    geom->spans.back().count += n;
}

void Ctx::tri(int32_t i0, int32_t i1, int32_t i2, uint8_t edges, const Vtx* prov) {
    const int32_t so_slots[3] = {i0, i1, i2};
    if (gsp && !in_gs) return geometry(so_slots, 3);
    if (!capture(so_slots, 3)) return;
    stat(abi::PipeQueryType::kClipInvocations);
    Vtx* v[3] = {vtx(i0), vtx(i1), vtx(i2)};
    if (!prov) prov = flat_first ? v[0] : v[2];
    if (geom) {
        if (!select(prov, v, 3) || culled(v, 3)) return;
        const uint64_t co = v[0]->code | v[1]->code | v[2]->code, ca = v[0]->code & v[1]->code & v[2]->code;
        if ((co & kCodeKilled) || (ca & ~0x7full)) return;
        if (co & ~0x7full) {
            Vtx** in = poly[0].data();
            uint32_t n = 3;
            for (uint32_t i = 0; i < 3; ++i) in[i] = v[i];
            for (uint32_t p = kPlaneUser; p < kPlaneUser + ncd && n >= 3; ++p) {
                if (!(co >> p & 1)) continue;
                Vtx** out = in == poly[0].data() ? poly[1].data() : poly[0].data();
                uint32_t m = 0;
                for (uint32_t i = 0; i < n; ++i) {
                    Vtx* a = in[i];
                    Vtx* b = in[(i + 1) % n];
                    const float da = dist(a, p), db = dist(b, p);
                    const bool ia = da >= 0.0f, ib_ = db >= 0.0f;
                    if (ia) out[m++] = a;
                    if (ia != ib_) {
                        Vtx* x = ia ? lerp_vtx(a, b, gr::clip_t(da, db)) : lerp_vtx(b, a, gr::clip_t(db, da));
                        if (!x) return;
                        out[m++] = x;
                    }
                }
                in = out, n = m;
            }
            if (n < 3) return;
            for (uint32_t i = 1; i + 1 < n; ++i) {
                Vtx* tv[3] = {in[0], in[i], in[i + 1]};
                emit_geom(PipePrim::kTriangles, tv, 3);
            }
            return;
        }
        if (prov != (flat_first ? v[0] : v[2])) {
            Vtx* r[3] = {v[0], v[1], v[2]};
            if (prov == v[1]) { r[0] = v[1], r[1] = v[2], r[2] = v[0]; }
            else if (prov == v[2] && flat_first) { r[0] = v[2], r[1] = v[0], r[2] = v[1]; }
            else if (prov == v[0] && !flat_first) { r[0] = v[1], r[1] = v[2], r[2] = v[0]; }
            if (!flat_first && prov == v[1]) { r[0] = v[2], r[1] = v[0], r[2] = v[1]; }
            emit_geom(PipePrim::kTriangles, r, 3);
        } else {
            emit_geom(PipePrim::kTriangles, v, 3);
        }
        return;
    }
    const uint8_t ef[3] = {uint8_t(edges & 1), uint8_t(edges >> 1 & 1), uint8_t(edges >> 2 & 1)};
    face(v, ef, 3, prov, 0, 1);
}

// Room for clipping a polygon of n vertices: the polygon buffers and the scratch vertices of select() and the clipper
bool Ctx::poly_room(uint32_t n) {
    const uint32_t need = n + kPlaneUser + ncd + 4, sc = 2 * (kPlaneUser + ncd) + 9 + n;
    if (poly[0].size() < need)
        for (uint32_t k = 0; k < 2; ++k)
            if (!poly[k].resize(need) || !pflag[k].resize(need) || !vpoly[k].resize(need) || !vflag[k].resize(need) || !snap.resize(2 * need))
                return false;
    if (scratch_cap < sc) { // no scratch vertex is in use here
        if (!scratch.resize(size_t(sc) * vstride)) return false;
        scratch_cap = sc;
    }
    return true;
}

// A polygon of n vertices, ef their edge flags, rotated to start at vertex apex: the filled fan's centre; prims, the
// triangles it counts for the statistics
void Ctx::face(Vtx** v, const uint8_t* ef, uint32_t n, const Vtx* prov, uint32_t apex, uint32_t prims) {
    if (!poly_room(n) || !select(prov, v, n) || culled(v, n)) return;
    uint64_t co = 0, ca = ~0ull;
    for (uint32_t i = 0; i < n; ++i) co |= v[i]->code, ca &= v[i]->code;
    if ((co & kCodeKilled) || ca) return;
    if (!co && !apex && n >= 3 && st->rs.poly_front == PipePolyMode::kFill && st->rs.poly_back == PipePolyMode::kFill) {
        // A filled, unclipped face uses neither temporary vertices nor edge flags.
        stat(abi::PipeQueryType::kClipPrims, prims);
        polygon(v, ef, n, prov);
        return;
    }
    // bit 0: edge to the next vertex is a boundary edge, bit 1: original vertex, bit 2: the polygon's first vertex
    Vtx** in = poly[0].data();
    uint8_t* fin = pflag[0].data();
    for (uint32_t i = 0; i < n; ++i) {
        const uint32_t k = (i + apex) % n;
        in[i] = v[k], fin[i] = static_cast<uint8_t>(2 | (ef[k] & 1) | (k ? 0 : 4));
    }

    // Sutherland-Hodgman, each edge interpolated from its inside end. x and y first: they keep w > 0 but at x = y = 0,
    // while a vertex at w ~ 0 leaves noperspective values no precision; near and far put z exactly on their plane.
    for (uint32_t p = 0; p < kPlaneUser + ncd && n >= 3 && co; ++p) {
        if (!(co >> p & 1)) continue;
        Vtx** out = in == poly[0].data() ? poly[1].data() : poly[0].data();
        uint8_t* fout = fin == pflag[0].data() ? pflag[1].data() : pflag[0].data();
        if ((n = clip_poly(in, fin, n, out, fout, p, false)) == kNone) return;
        in = out, fin = fout;
    }
    if (n < 3) return;
    for (uint32_t i = 0; i < n && co; ++i)
        if (!(fin[i] & 2)) to_window(in[i]);
    stat(abi::PipeQueryType::kClipPrims, prims);
    polygon(in, fin, n, prov);
}

void Ctx::line_prim(int32_t i0, int32_t i1) {
    const int32_t so_slots[2] = {i0, i1};
    if (gsp && !in_gs) return geometry(so_slots, 2);
    if (!capture(so_slots, 2)) return;
    stat(abi::PipeQueryType::kClipInvocations);
    Vtx* v[2] = {vtx(i0), vtx(i1)};
    const bool drawn = select(v[flat_first ? 0 : 1], v, 2) && !culled(v, 2);
    if (geom) {
        if (!drawn) return;
        Vtx *a = v[0], *b = v[1];
        const uint64_t co = a->code | b->code;
        if ((co & kCodeKilled) || ((a->code & b->code) & ~0x7full)) return;
        if (co & ~0x7full) {
            float t0 = 0.0f, t1 = 1.0f;
            for (uint32_t p = kPlaneUser; p < kPlaneUser + ncd; ++p) {
                if (!(co >> p & 1)) continue;
                const float da = dist(a, p), db = dist(b, p);
                if (da < 0.0f && db < 0.0f) return;
                if (da < 0.0f) t0 = fm::max(t0, gr::clip_t(da, db));
                else if (db < 0.0f) t1 = fm::min(t1, gr::clip_t(da, db));
            }
            if (!(t0 < t1)) return;
            Vtx* na = t0 > 0.0f ? lerp_vtx(a, b, t0) : a;
            Vtx* nb = t1 < 1.0f ? lerp_vtx(a, b, t1) : b;
            if (!na || !nb) return;
            Vtx* lv[2] = {na, nb};
            emit_geom(PipePrim::kLines, lv, 2);
            return;
        }
        emit_geom(PipePrim::kLines, v, 2);
        return;
    }
    Vtx *a = v[0], *b = v[1];
    const uint64_t ca = line_code(a), cb = line_code(b), co = ca | cb;
    if ((co & kCodeKilled) || (ca & cb)) return;
    const float* flat = attr(flat_first ? a : b);
    if (!drawn) return;
    if (!co) return stat(abi::PipeQueryType::kClipPrims), line(a, b, true, 0.0f, flat);
    float t0 = 0.0f, t1 = 1.0f;
    for (uint32_t p = 0; p < kPlaneUser + ncd; ++p) {
        if (!(co >> p & 1)) continue;
        const float da = line_dist(a, p), db = line_dist(b, p);
        if (da < 0.0f && db < 0.0f) return;
        if (da < 0.0f) t0 = fm::max(t0, gr::clip_t(da, db));
        else if (db < 0.0f) t1 = fm::min(t1, gr::clip_t(da, db));
    }
    if (!(t0 < t1)) return;
    Vtx* na = t0 > 0.0f ? lerp_vtx(a, b, t0) : a;
    Vtx* nb = t1 < 1.0f ? lerp_vtx(a, b, t1) : b;
    if (!na || !nb) return;
    if (na != a) to_window(na);
    if (nb != b) to_window(nb);
    stat(abi::PipeQueryType::kClipPrims);
    line(na, nb, true, 0.0f, flat);
}

void Ctx::point_prim(int32_t i0) {
    if (gsp && !in_gs) return geometry(&i0, 1);
    if (!capture(&i0, 1)) return;
    stat(abi::PipeQueryType::kClipInvocations);
    Vtx* v = vtx(i0);
    if (!select(v, &v, 1) || culled(&v, 1)) return;
    if (geom) {
        if (v->code & (kCodeKilled | ~0xffull)) return;
        emit_geom(PipePrim::kPoints, &v, 1);
        return;
    }
    const float x = v->clip[0], y = v->clip[1], w = v->clip[3];
    if (v->code & (kCodeKilled | 0x70 | ~0xffull)) return; // near, far, w and user planes
    if (!(x >= -w && x <= w && y >= -w && y <= w)) return;  // points are clipped by their center
    stat(abi::PipeQueryType::kClipPrims);
    point(v, true, 0.0f, attr(v));
}

// ---------------------------------------------------------------------------------------------
// Polygons, lines and points to triangles

// A window coordinate on the card's grid (grid_bits()), as polygon() snaps its vertices; else unchanged
float Ctx::on_grid(float w) const {
    const uint32_t bits = grid_bits();
    return bits && bits < kSubBits ? static_cast<float>(grid_snap(w, bits)) / kSub : w;
}

void Ctx::polygon(Vtx* const* pv, const uint8_t* fl, uint32_t n, const Vtx* prov) {
    int32_t* X = snap.data();
    int32_t* Y = X + n;
    if (const uint32_t bits = grid_bits(); bits && bits < kSubBits) { // to the nearest (or the lower) point of the card's grid
        for (uint32_t i = 0; i < n; ++i) X[i] = grid_snap(pv[i]->win[0], bits), Y[i] = grid_snap(pv[i]->win[1], bits);
    } else {
        for (uint32_t i = 0; i < n; ++i) X[i] = gr::snap(pv[i]->win[0]), Y[i] = gr::snap(pv[i]->win[1]);
    }
    uint32_t bi;
    const int64_t area = gr::fan_area(X, Y, n, bi);
    // negative area is counter-clockwise with y down; zero area is back-facing (GL 4.6 section 14.6.1)
    const bool front = area && (area < 0) == front_ccw;
    const abi::PipeCull cull = st->rs.cull;
    if (cull == abi::PipeCull::kFrontAndBack || (cull == abi::PipeCull::kFront && front) ||
        (cull == abi::PipeCull::kBack && !front))
        return;
    const PipePolyMode mode = front ? st->rs.poly_front : st->rs.poly_back;
    if (!area && mode == PipePolyMode::kFill) return;
    // Early scissor/viewport bounding-box rejection before polygon offset and triangle fan setup.
    if (mode == PipePolyMode::kFill && !batch) {
        const Rect32& rc = views[cur_view].tri;
        int32_t minx = X[0], maxx = X[0], miny = Y[0], maxy = Y[0];
        for (uint32_t i = 1; i < n; ++i) {
            if (X[i] < minx) minx = X[i];
            if (X[i] > maxx) maxx = X[i];
            if (Y[i] < miny) miny = Y[i];
            if (Y[i] > maxy) maxy = Y[i];
        }
        const int32_t px0 = (minx - kHalf + kSub - 1) >> kSubBits, px1 = (maxx - kHalf) >> kSubBits;
        const int32_t py0 = (miny - kHalf + kSub - 1) >> kSubBits, py1 = (maxy - kHalf) >> kSubBits;
        if (px1 < rc.x0 || px0 >= rc.x1 || py1 < rc.y0 || py0 >= rc.y1 || px0 > px1 || py0 > py1) return;
    }
    const uint32_t oflag = mode == PipePolyMode::kFill   ? abi::kPipeRsOffsetFill
                           : mode == PipePolyMode::kLine ? abi::kPipeRsOffsetLine
                                                         : abi::kPipeRsOffsetPoint;
    float offset = 0.0f;
    if (st->rs.flags & oflag) {
        const int32_t tx[3] = {X[0], X[bi], X[bi + 1]}, ty[3] = {Y[0], Y[bi], Y[bi + 1]};
        const float z[3] = {pv[0]->win[2], pv[bi]->win[2], pv[bi + 1]->win[2]};
        float zmax = 0.0f;
        for (uint32_t i = 0; i < n; ++i) zmax = fm::max(zmax, fm::fabs(pv[i]->win[2]));
        offset = gr::offset(tx, ty, z, zres, zmax, st->rs);
    }
    const float* flat = attr(prov);
    if (mode == PipePolyMode::kFill) {
        Tri t;
        t.flat = flat, t.front = front, t.kind = kPrimTri, t.offset = offset, t.rect = &views[cur_view].tri;
        t.px = t.py = t.psize = 0.0f;
        for (uint32_t i = 1; i + 1 < n; ++i) {
            const uint32_t idx[3] = {0, i, i + 1};
            const int64_t a = int64_t{X[i] - X[0]} * (Y[i + 1] - Y[0]) - int64_t{X[i + 1] - X[0]} * (Y[i] - Y[0]);
            if (!a || (a < 0) != (area < 0)) continue; // slivers from clipping round-off
            if (batch) {
                if (batch_failed || batch->vertices.size() + 3 > batch->limit) {
                    batch_failed = true;
                    return;
                }
                for (int k = 0; k < 3; ++k) {
                    const Vtx* v = pv[idx[k]];
                    const Corner c{v->win[0], v->win[1], v, v, 0.0f, {}, {}};
                    batch_vertex(c, batch->prims && batch->offset_baked ? offset : 0.0f, front, flat);
                }
            } else {
                for (int k = 0; k < 3; ++k) {
                    const Vtx* v = pv[idx[k]];
                    t.X[k] = X[idx[k]], t.Y[k] = Y[idx[k]], t.z[k] = v->win[2], t.q[k] = v->win[3], t.a[k] = attr(v);
                }
                raster(t);
            }
        }
    } else {
        // Unfilled: the polygon clipped to the view volume rather than the guard band, with the edges along its planes
        // (GL 4.6 section 13.7, 14.6.4); then the boundary edges, or the vertices starting one
        Vtx* const* cv = pv;
        const uint8_t* cf = fl;
        uint32_t cn = n;
        uint64_t co = 0;
        for (uint32_t i = 0; i < n; ++i) co |= line_code(pv[i]) & 0xf;
        for (uint32_t p = 0; p < 4 && cn >= 3; ++p) {
            if (!(co >> p & 1)) continue;
            Vtx** out = cv == vpoly[0].data() ? vpoly[1].data() : vpoly[0].data();
            uint8_t* fout = cf == vflag[0].data() ? vflag[1].data() : vflag[0].data();
            if ((cn = clip_poly(cv, cf, cn, out, fout, p, true)) == kNone) return;
            for (uint32_t i = 0; i < cn; ++i)
                if (!(fout[i] & 2)) to_window(out[i]);
            cv = out, cf = fout;
        }
        if (cn < 3) return;
        stip = 0; // at the first edge of the polygon, not at the others
        uint32_t first = 0;
        while (first + 1 < cn && !(cf[first] & 4)) ++first;
        if (!(cf[first] & 4)) first = 0;
        for (uint32_t j = 0; j < cn; ++j) {
            const uint32_t i = (first + j) % cn;
            if (!(cf[i] & 1)) continue;
            if (mode == PipePolyMode::kLine) line(cv[i], cv[(i + 1) % cn], front, offset, flat);
            else point(cv[i], front, offset, flat);
        }
    }
}

// Window parameter of the position (x, y) on a line: (p - pa) . (pb - pa) / |pb - pa|^2 (GL 4.6 equation 14.5), or
// by the major axis coordinate alone with Raster::line_major
static float line_t(const Tri& t, float x, float y) {
    const double dx = t.ldx, dy = t.ldy;
    if (t.lmajor) return static_cast<float>(t.ymajor ? (double(y) - t.ly) / dy : (double(x) - t.lx) / dx);
    return static_cast<float>(((double(x) - t.lx) * dx + (double(y) - t.ly) * dy) / (dx * dx + dy * dy));
}

// Lines are parallelograms extended along the minor axis (GL aliased / Vulkan non-strict lines):
// one pixel per major-axis column for width 1, half-open at the end point.
void Ctx::line(const Vtx* a, const Vtx* b, bool front, float offset, const float* flat) {
    // ends on the card's grid (grid_bits()) before the stipple counter's span, as the hardware snaps them
    const float xa = on_grid(a->win[0]), ya = on_grid(a->win[1]), xb = on_grid(b->win[0]), yb = on_grid(b->win[1]);
    const float ex[4] = {xa, xb, xb, xa}, ey[4] = {ya, yb, yb, ya};
    const float dx = xb - xa, dy = yb - ya;
    if (dx == 0.0f && dy == 0.0f) return;
    const float h = line_w * 0.5f;
    const float ox = fm::fabs(dx) >= fm::fabs(dy) ? 0.0f : h, oy = ox == 0.0f ? h : 0.0f;
    const float sgn[4] = {-1.0f, -1.0f, 1.0f, 1.0f};
    int32_t X[4], Y[4];
    // the start column in and the end column out in every direction (diamond exit at pixel centres): raster()'s tie
    // rule of lines, or with Raster::line_back the ends a subpixel back
    const bool back = st->rs.line_back && !line_aa;
    const int32_t bx = back && ox == 0.0f ? (dx > 0.0f ? 1 : -1) : 0, by = back && ox != 0.0f ? (dy > 0.0f ? 1 : -1) : 0;
    for (int k = 0; k < 4; ++k) {
        X[k] = fm::iround(fm::clamp(ex[k] + sgn[k] * ox, -kCoordClamp, kCoordClamp) * kSub) - bx;
        Y[k] = fm::iround(fm::clamp(ey[k] + sgn[k] * oy, -kCoordClamp, kCoordClamp) * kSub) - by;
    }
    Tri t;
    t.flat = flat, t.front = front, t.kind = kPrimLine, t.offset = offset, t.rect = &views[cur_view].line;
    t.px = t.py = t.psize = 0.0f;
    t.lx = xa, t.ly = ya, t.ldx = dx, t.ldy = dy, t.lcount = static_cast<uint32_t>(stip), t.ymajor = ox != 0.0f;
    t.lmajor = st->rs.line_major && !line_aa, t.lback = back;
    if (line_aa) {
        // Antialiased: the rectangle of the line's width around the segment, grown one pixel for partial coverage
        const float len = fm::sqrt(dx * dx + dy * dy), ux = dx / len, uy = dy / len, ah = line_aw * 0.5f;
        t.aa = true, t.ux = ux, t.uy = uy, t.len = len, t.lh = ah, t.lstip = stip;
        stip += len;
        const float nx = -uy * (ah + 1.0f), ny = ux * (ah + 1.0f);
        const float cxs[4] = {xa - ux - nx, xb + ux - nx, xb + ux + nx, xa - ux + nx};
        const float cys[4] = {ya - uy - ny, yb + uy - ny, yb + uy + ny, ya - uy + ny};
        for (int k = 0; k < 4; ++k) {
            X[k] = fm::iround(fm::clamp(cxs[k], -kCoordClamp, kCoordClamp) * kSub);
            Y[k] = fm::iround(fm::clamp(cys[k], -kCoordClamp, kCoordClamp) * kSub);
        }
    } else {
        const gr::LineSpan sp = t.ymajor ? gr::line_span(ya, yb, back) : gr::line_span(xa, xb, back);
        t.lfirst = sp.first, t.lstep = sp.step;
        stip += static_cast<float>(sp.count);
        if (batch) return batch_line(a, b, X, Y, t, sp.count, front, offset, flat);
    }
    if (batch) {
        if (t.lstip != 0.0f && (st->rs.flags & abi::kPipeRsLineStipple)) return void(batch_failed = true);
        Corner c[4];
        for (int k = 0; k < 4; ++k) {
            // on the card's grid, the coverage geometry where the card has the vertex
            const float x = on_grid(static_cast<float>(X[k]) / kSub), y = on_grid(static_cast<float>(Y[k]) / kSub), px = x - xa, py = y - ya;
            c[k] = {x, y, a, b, line_t(t, x, y), {}, {py * t.ux - px * t.uy, px * t.ux + py * t.uy, t.len, t.lh}};
        }
        return batch_quad(c, offset, front, flat);
    }
    // The corners carry the values at their own t, which makes them a linear function of the position
    float cz[4], cq[4];
    for (int k = 0; k < 4; ++k)
        line_corner(a, b, line_t(t, static_cast<float>(X[k]) / kSub, static_cast<float>(Y[k]) / kSub), lcorner.data() + size_t(k) * n_np, cz[k], cq[k]);
    constexpr int kIdx[2][3] = {{0, 1, 2}, {0, 2, 3}};
    for (const auto& tri : kIdx) {
        for (int k = 0; k < 3; ++k) {
            const int c = tri[k];
            t.X[k] = X[c], t.Y[k] = Y[c], t.z[k] = cz[c], t.q[k] = cq[c], t.a[k] = lcorner.data() + size_t(c) * n_np;
        }
        raster(t);
    }
}

// The inputs of a line at window parameter t (GL 4.6 section 14.5.1 equations 14.6 and 14.7): perspective ones at the
// clip parameter of t, noperspective ones and the depth at t itself
void Ctx::line_corner(const Vtx* a, const Vtx* b, float t, float* out, float& z, float& q) const {
    const float qa = a->win[3], qb = b->win[3];
    q = gr::lerp(qa, qb, t), z = gr::lerp(a->win[2], b->win[2], t);
    const float s = q != 0.0f ? t * qb / q : t;
    const float *fa = attr(a), *fb = attr(b);
    for (uint32_t k = 0; k < n_lin; ++k) out[k] = gr::lerp(fa[k], fb[k], s);
    for (uint32_t k = n_lin; k < n_np; ++k) out[k] = gr::lerp(fa[k], fb[k], t);
}

// Whether the triangle of subpixel corners X, Y covers the sample (sx, sy) as raster() decides: top-left rule, for
// lines of major direction (bx, by) ties in where the edge's inward normal points along it
static bool covers(const int32_t* X, const int32_t* Y, int64_t sx, int64_t sy, int64_t bx, int64_t by) {
    const int64_t area = int64_t{X[1] - X[0]} * (Y[2] - Y[0]) - int64_t{X[2] - X[0]} * (Y[1] - Y[0]);
    if (!area) return false;
    const int o[3] = {0, area < 0 ? 2 : 1, area < 0 ? 1 : 2};
    for (int k = 0; k < 3; ++k) {
        const int i = o[k], j = o[(k + 1) % 3];
        const int64_t dx = X[j] - X[i], dy = Y[j] - Y[i], d = dx * by - dy * bx;
        const int64_t thr = d ? (d > 0 ? 0 : 1) : (dy < 0 || (dy == 0 && dx > 0)) ? 0 : 1;
        if (dx * (sy - Y[i]) - dy * (sx - X[i]) < thr) return false;
    }
    return true;
}

// An aliased line of a raster batch: the pixels line() lights, as rectangles on the pixel borders, one per run of
// major axis pixels with the same minor extent and stipple bits set; no edge passes a pixel centre, so the card's
// grid and fill rule decide nothing. The inputs are those of line()'s plane, a function of the major coordinate.
void Ctx::batch_line(const Vtx* a, const Vtx* b, const int32_t* X, const int32_t* Y, const Tri& t, uint32_t count, bool front,
                     float offset, const float* flat) {
    const int32_t* M = t.ymajor ? Y : X; // major, minor coordinates of the corners
    const int32_t* N = t.ymajor ? X : Y;
    if (M[1] == M[0] || M[2] == M[3]) return;
    const int64_t bx = t.lback || t.ymajor ? 0 : t.ldx > 0.0f ? 1 : -1, by = t.lback || !t.ymajor ? 0 : t.ldy > 0.0f ? 1 : -1;
    const bool stipple = st->rs.flags & abi::kPipeRsLineStipple;
    const uint32_t factor = st->rs.line_factor ? st->rs.line_factor : 1u, pattern = st->rs.line_pattern;
    const int32_t t0[3] = {0, 1, 2}, t1[3] = {0, 2, 3};
    int32_t TX[2][3], TY[2][3];
    for (int k = 0; k < 3; ++k) TX[0][k] = X[t0[k]], TY[0][k] = Y[t0[k]], TX[1][k] = X[t1[k]], TY[1][k] = Y[t1[k]];
    auto lit = [&](int32_t mj, int32_t mn) {
        const int64_t sm = int64_t{mj} * kSub + kHalf, sn = int64_t{mn} * kSub + kHalf;
        const int64_t sx = t.ymajor ? sn : sm, sy = t.ymajor ? sm : sn;
        return covers(TX[0], TY[0], sx, sy, bx, by) || covers(TX[1], TY[1], sx, sy, bx, by);
    };
    auto corner = [&](int32_t mj, int32_t mn) {
        const float fm_ = static_cast<float>(mj), fn = static_cast<float>(mn), x = t.ymajor ? fn : fm_, y = t.ymajor ? fm_ : fn;
        return Corner{x, y, a, b, line_t(t, x, y), {}, {}};
    };
    int32_t run_lo = 0, run_hi = 0, r0 = 0, r1 = -1; // open run: major pixels, minor rows
    auto flush = [&] {
        if (r1 < r0) return;
        Corner c[4] = {corner(run_lo, r0), corner(run_hi + 1, r0), corner(run_hi + 1, r1 + 1), corner(run_lo, r1 + 1)};
        batch_quad(c, offset, front, flat);
        r1 = r0 - 1;
    };
    for (uint32_t i = 0; i < count && !batch_failed; ++i) {
        const int32_t k = t.lfirst + static_cast<int32_t>(i) * t.lstep;
        if (stipple && !(pattern >> ((t.lcount + i) / factor & 15u) & 1u)) {
            flush();
            continue;
        }
        // minor extent at the pixel centre from both sides, then the pixels lit near it
        const double cm = double(k) * kSub + kHalf;
        const double na = N[0] + (cm - M[0]) * (N[1] - N[0]) / (double(M[1]) - M[0]);
        const double nb = N[3] + (cm - M[3]) * (N[2] - N[3]) / (double(M[2]) - M[3]);
        const int32_t lo = static_cast<int32_t>(fm::floor(static_cast<float>((na < nb ? na : nb) / kSub))) - 1;
        const int32_t hi = static_cast<int32_t>(fm::ceil(static_cast<float>((na < nb ? nb : na) / kSub))) + 1;
        int32_t q0 = 0, q1 = -1;
        for (int32_t r = lo; r <= hi; ++r)
            if (lit(k, r)) {
                if (q1 < q0) q0 = r;
                q1 = r;
            }
        const int32_t mk = k < run_lo ? k : run_lo, Mk = k > run_hi ? k : run_hi;
        if (q1 >= q0 && r1 >= r0 && q0 == r0 && q1 == r1 && (k == run_hi + 1 || k == run_lo - 1)) {
            run_lo = mk, run_hi = Mk;
            continue;
        }
        flush();
        if (q1 >= q0) run_lo = run_hi = k, r0 = q0, r1 = q1;
    }
    flush();
}

// The quad of corners c, in order around it, as two triangles wound as a face of its facing
void Ctx::batch_quad(Corner* c, float offset, bool front, const float* flat) {
    if (batch_failed || batch->vertices.size() + 6 > batch->limit) return void(batch_failed = true);
    const float area = (c[1].x - c[0].x) * (c[2].y - c[0].y) - (c[2].x - c[0].x) * (c[1].y - c[0].y);
    if (area == 0.0f || fm::isnan(area)) return;
    static constexpr uint8_t kFwd[6] = {0, 1, 2, 0, 2, 3}, kRev[6] = {0, 2, 1, 0, 3, 2};
    const uint8_t* o = ((area < 0.0f) == front_ccw) == front ? kFwd : kRev;
    for (uint32_t k = 0; k < 6; ++k) batch_vertex(c[o[k]], offset, front, flat);
}

// A vertex of a raster batch: inputs perspective-correct from a to b, noperspective ones linear in the window
// Inline at the triangle call site so the zero interpolation weight
// eliminates the line and point interpolation arithmetic.
[[gnu::always_inline]] inline void Ctx::batch_vertex(const Corner& c, float offset, bool front, const float* flat) {
    const float t = c.t, qa = c.a->win[3], qb = c.b->win[3];
    const float q = t == 0.0f ? qa : t == 1.0f ? qb : gr::lerp(qa, qb, t);
    const float z = (t == 0.0f ? c.a->win[2] : t == 1.0f ? c.b->win[2] : gr::lerp(c.a->win[2], c.b->win[2], t)) + offset;
    const float ka = q != 0.0f ? (1.0f - t) * qa / q : 1.0f - t, kb = q != 0.0f ? t * qb / q : t;
    auto value = [&](const FsIn& fi, float o[4]) {
        if (fi.kind == kFsFragCoord) {
            o[0] = c.x, o[1] = fc.scale * c.y + fc.offset, o[2] = z, o[3] = q;
        } else if (fi.kind == kFsPointCoord) {
            o[0] = c.pc[0], o[1] = c.pc[1], o[2] = 0.0f, o[3] = 1.0f;
        } else if (fi.kind == kFsLineAa) {
            for (int k = 0; k < 4; ++k) o[k] = c.aa[k];
        } else if (fi.kind == kFsFrontFace) {
            for (int k = 0; k < 4; ++k) o[k] = front ? 1.0f : 0.0f;
        } else {
            const uint32_t off = front ? fi.off : fi.off_back;
            const float* va = (fi.kind == kFsFlat ? flat : attr(c.a)) + off;
            if (fi.kind == kFsFlat || t == 0.0f) {
                __builtin_memcpy(o, va, 4 * sizeof(float));
                return;
            }
            const float* vb = attr(c.b) + off;
            for (int k = 0; k < 4; ++k)
                o[k] = t == 1.0f ? vb[k] : fi.np ? gr::lerp(va[k], vb[k], t) : va[k] * ka + vb[k] * kb;
        }
    };
    float v[4] = {};
    if (!fins.empty()) value(fins[batch->input], v);
    if (!batch->vertices.push({c.x, c.y, z, q, {v[0], v[1], v[2], v[3]}})) batch_failed = true;
    for (uint32_t j = 1; !fins.empty() && j < batch->ninputs; ++j) {
        value(fins[j], v);
        if (!batch->extra.append(v, 4)) batch_failed = true;
    }
}

// flat: the provoking vertex's attributes for the points of an unfilled polygon (GL 3.2 section 2.19.7)
void Ctx::point(const Vtx* v, bool front, float offset, const float* flat) {
    float s = v->psize, x = on_grid(v->win[0]), y = on_grid(v->win[1]);
    if (point_grid) { // integer width centred on GL's pixel grid (GL 2.1 section 3.4.1): GL's y may run against the rows
        s = fm::max(fm::round_even(s), 1.0f);
        if (static_cast<int32_t>(s) & 1) x = fm::floor(x) + 0.5f, y = win_lower ? fm::ceil(y) - 0.5f : fm::floor(y) + 0.5f;
        else x = fm::floor(x + 0.5f), y = win_lower ? fm::ceil(y - 0.5f) : fm::floor(y + 0.5f);
    }
    const float h = s * 0.5f + (point_aa ? 1.0f : 0.0f);
    const float cxs[4] = {x - h, x + h, x + h, x - h}, cys[4] = {y - h, y - h, y + h, y + h};
    Tri t;
    t.flat = flat ? flat : attr(v), t.front = front, t.kind = kPrimPoint, t.offset = offset, t.rect = &views[cur_view].point;
    t.px = x, t.py = y, t.psize = s, t.aa = point_aa, t.round = point_round;
    if (batch) {
        // aliased: edges on the pixel borders around the centres the square covers
        Corner c[4];
        for (int k = 0; k < 4; ++k) {
            float cx = static_cast<float>(fm::iround(fm::clamp(cxs[k], -kCoordClamp, kCoordClamp) * kSub)) / kSub;
            float cy = static_cast<float>(fm::iround(fm::clamp(cys[k], -kCoordClamp, kCoordClamp) * kSub)) / kSub;
            if (!point_aa) cx = fm::ceil(cx - 0.5f), cy = fm::ceil(cy - 0.5f);
            else cx = on_grid(cx), cy = on_grid(cy);
            const float pt = 0.5f + (cy - y) / s;
            c[k] = {cx, cy, v, v, 0.0f, {0.5f + (cx - x) / s, pc_lower ? 1.0f - pt : pt}, {}};
        }
        return batch_quad(c, offset, front, t.flat);
    }
    constexpr int kIdx[2][3] = {{0, 1, 2}, {0, 2, 3}};
    for (const auto& tri : kIdx) {
        for (int k = 0; k < 3; ++k) {
            t.X[k] = fm::iround(fm::clamp(cxs[tri[k]], -kCoordClamp, kCoordClamp) * kSub);
            t.Y[k] = fm::iround(fm::clamp(cys[tri[k]], -kCoordClamp, kCoordClamp) * kSub);
            t.z[k] = v->win[2], t.q[k] = v->win[3], t.a[k] = attr(v);
        }
        raster(t);
    }
}

} // namespace gpu::sw::detail
