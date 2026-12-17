// GLSL program linker: uniform/sampler layout, varying matching, attribute locations, reflection
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/glsl/internal.h"

namespace gpu::shader::glsl {
namespace {

constexpr uint32_t kMaxAttribLocs = 16;

struct UniSym {
    const Shader* sh[kLinkStages] = {};
    StageWords sym;
    Type type;     // declared type (from the first stage)
    uint32_t size = 0; // active array size
    StageWords slot, unit; // first vec4 slot and first sampler per stage
    uint32_t samp = kNone;
    uint8_t comp[kLinkStages] = {};                    // first component of a packed scalar or vector
    uint8_t stages = 0;
    const Shader* init_sh = nullptr; // stage whose declaration has the initializer
    uint32_t init_sym = kNone;

    uint32_t first() const { // a stage that uses it
        uint32_t s = 0;
        while (s + 1 < kLinkStages && !sh[s]) ++s;
        return s;
    }
};

constexpr const char* kStageName[] = {"vertex", "fragment", "compute", "geometry", "tessellation control", "tessellation evaluation"}; // by Stage

// Captured part of an output: its type, its place behind the start of the output in slots and, packed, in components
struct LocUse { // components of one location taken by the inputs or outputs of a stage
    uint8_t mask = 0;
    uint16_t interp = 0;
    Base base = Base::kVoid;
};

struct CapSym {
    uint32_t sym = kNone; // kNone: elem components of the buffer are left out, 0 for gl_NextBuffer
    Type type;
    uint32_t slot = 0, comp = 0;
    uint32_t elem = kNone; // element of the output itself
    uint32_t name = 0;     // in Program::strings
    uint32_t buffer = 0, offset = kNone; // bytes, with layout(xfb_offset)
};

bool subscript(const char* name, size_t len, size_t& base, uint32_t& idx);


// Stages of a program
struct StageList {
    uint32_t v[kLinkStages] = {}, n = 0;
    const uint32_t* begin() const { return v; }
    const uint32_t* end() const { return v + n; }
};

struct Linker {
    const Shader& vs;
    const Shader& fs;
    const Shader* shs[kLinkStages];
    StageList all; // ascending
    Program& p;
    bool separable = false;
    bool ok = true;
    Vec<Use> use[kLinkStages];
    Vec<uint8_t> fused[kLinkStages];
    Vec<SymLink> links[kLinkStages];
    Vec<UniSym> unis;
    struct LocDecl { const char* name; uint32_t loc, count; };
    Vec<LocDecl> loc_decls;    // uniforms with layout(location)
    uint32_t next_loc = kNone; // of the next leaf flatten() adds
    Vec<uint32_t> block_at[kLinkStages]; // program block of every block a stage declares
    Vec<CapSym> caps;
    uint32_t sbufs[kLinkStages] = {}; // storage buffers of every stage
    uint32_t top_size = 1, top_stride = 0; // of the members block_uniforms() lists

    Linker(const Shader& v, const Shader& f, const Shader* gs, const Shader* tc, const Shader* te, Program& out, bool sep)
        : vs(v), fs(f), shs{&v, &f, gs, tc, te}, p(out), separable(sep) {
        for (uint32_t s = 0; s < kLinkStages; ++s)
            if (p.has(s)) all.v[all.n++] = s;
    }

    const StageList& stages() const { return all; }
    // The present stage after s in the pipeline
    uint32_t next(uint32_t s) const {
        bool seen = false;
        for (uint32_t o : kPipeOrder) {
            if (seen && p.has(o)) return o;
            seen |= o == s;
        }
        return kNone;
    }
    const char* stage_name(uint32_t s) const { return kStageName[kind(s)]; }
    uint32_t kind(uint32_t s) const { return static_cast<uint32_t>(st(s).stage); } // index of per-stage limits
    uint32_t last() const { return p.last(); } // the stage before rasterization
    const Shader& ls() const { return st(last()); }
    const Shader& st(uint32_t i) const { return *shs[i]; }
    uint32_t stage_of(const Shader* sh) const {
        uint32_t s = 0;
        while (shs[s] != sh) ++s;
        return s;
    }
    void error(const char* a, const char* b = "", const char* c = "") {
        Str s;
        s << "error: " << a << b << c << '\n';
        log_str(p.log, s.c_str());
        ok = false;
    }
    void error_pair(const char* a, const char* b, const char* c, uint32_t s0, uint32_t s1) {
        Str s;
        s << c << stage_name(s0) << " and " << stage_name(s1) << " shader";
        error(a, b, s.c_str());
    }
    uint32_t add_str(const char* s) {
        const uint32_t off = static_cast<uint32_t>(p.strings.size());
        while (*s) p.strings.push(*s++);
        p.strings.push(0);
        return off;
    }
    uint32_t find_sym(const Shader& sh, const char* name) const {
        for (uint32_t i = 0; i < sh.syms.size(); ++i)
            if ((sh.syms[i].flags & kSymGlobal) && str_eq(sh.names.str(sh.syms[i].name), name)) return i;
        return kNone;
    }

    // Size of dimension sd (see sized_dim) from the highest constant index
    uint32_t active_size(const Type& t, const Use& u, uint32_t dflt, uint32_t sd = 0) const {
        if (t.dims() <= sd) return 0;
        if ((u.flags & kSymDynIndex) || u.max_index < 0) return t.dim(sd) > 0 ? static_cast<uint32_t>(t.dim(sd)) : dflt;
        return static_cast<uint32_t>(u.max_index + 1);
    }

    // Uniforms with an initializer stay active unread (as Mesa: the application may set and query them)
    void keep_initialized(uint32_t s) {
        const Shader& sh = st(s);
        for (uint32_t i = 0; i < sh.syms.size(); ++i)
            if (sh.syms[i].qual == Qual::kUniform && sh.syms[i].block == kNone && sh.syms[i].value != kNone)
                use[s][i].flags |= kSymUsed;
    }
    void check_globals();
    void gather_uniforms();
    void layout_uniforms();
    uint32_t pack_uniforms(uint32_t s);
    void flatten(const UniSym& u, const Type& t, Str& name, const StageWords& slot, uint32_t samp, uint32_t n, bool top);
    void defaults(const UniSym& u);
    void blocks(bool buf);
    void counters();
    void list_active();
    uint32_t leaves(const Shader& sh, const Type& t) const;
    uint32_t explicit_loc(const char* name) const;
    uint32_t explicit_binding(const char* name);
    void reserve_locations();
    void subroutines(uint32_t s);
    void assign_locations();
    void block_uniforms(Vec<Uniform>& to, const Shader& sh, const Type& t, Str& name, uint32_t off, bool rowm, bool tight, uint32_t block, uint8_t stages);
    void varyings();
    void connect(uint32_t a, uint32_t b, bool patch);
    uint32_t pack_components(uint32_t a, uint32_t b, Qual from, Qual to);
    void match_stages(uint32_t a, uint32_t b);
    // Type of one vertex of an input or output
    static Type in_type(const Symbol& s) { return vertex_qual(s.qual) ? s.type.elem() : s.type; }
    // Type of a block member inside of the instance array
    static Type member_type(const IoBlock& b, Type t) {
        for (uint32_t k = b.arr.dims(); k--;) t = t.elem();
        return t;
    }
    // Name of instance k of a block array
    static void block_name(const Shader& sh, const IoBlock& b, uint32_t k, Str& name) {
        name << sh.names.str(b.name);
        for (Type d = b.arr; d.arr(); d = d.elem()) name << '[' << k / d.elem().count() << ']', k %= d.elem().count();
    }
    // User-defined output of a stage
    static uint32_t find_out(const Shader& sh, const char* name, Qual q) {
        for (uint32_t i = sh.prelude_syms; i < sh.syms.size(); ++i)
            if ((sh.syms[i].flags & kSymGlobal) && sh.syms[i].qual == q && str_eq(sh.names.str(sh.syms[i].name), name)) return i;
        return kNone;
    }
    static uint32_t find_bi(const Shader& sh, Bi bi, Qual q) {
        for (uint32_t i = 0; i < sh.prelude_syms; ++i)
            if (sh.syms[i].bi == bi && (sh.syms[i].qual == q || (!vertex_qual(q) && sh.syms[i].qual == Qual::kNone))) return i;
        return kNone;
    }
    // Output of pr that input i of co reads: the one at the same location, else the one of the same name
    static uint32_t match_out(const Shader& pr, const Shader& co, uint32_t i) {
        const Symbol& f = co.syms[i];
        const Qual q = f.qual == Qual::kPatchIn ? Qual::kPatchOut : out_qual(pr.stage);
        if (f.loc == kNone) return find_out(pr, co.names.str(f.name), q);
        for (uint32_t k = pr.prelude_syms; k < pr.syms.size(); ++k) {
            const Symbol& o = pr.syms[k];
            if ((o.flags & kSymGlobal) && o.qual == q && o.loc == f.loc && first_comp(o) == first_comp(f)) return k;
        }
        return kNone;
    }
    static uint8_t first_comp(const Symbol& s) { return s.comp == kNoComp ? 0 : s.comp; }
    // The rest of a separable program's interface is in other programs
    bool open_in(uint32_t a) const { return separable && (st(a).flags & kShFixedFunction); }
    bool open_out(uint32_t a, uint32_t b) const { return separable && a == last() && (st(b).flags & kShFixedFunction); }
    void aliasing(uint32_t s, Qual q);
    void expose(Vec<IoVar>& to, const Shader& sh, uint32_t sym, const SymLink& l, uint32_t n);
    void control_size();
    uint32_t pack_varyings(uint32_t a, uint32_t b, uint32_t first);
    void attributes(const AttribBinding* binds, size_t nb);
    void distances(Bi bi, uint32_t a, uint32_t b, uint32_t& next);
    void limit_distances(uint32_t s);
    bool capture_path(const char* nm, CapSym& cs, bool& whole);
    void capture_leaves(const CapSym& cs, Str& name, uint32_t& off);
    void capture_layouts();
    void capture_symbols(const Capture& c);
    void capture_decls(const Capture& c);
    void color_qualifiers();
    void frag_outputs(const AttribBinding* binds, size_t nb);
    void io_leaves(Vec<Resource>& to, const Shader& sh, const Type& t, Str& name, Resource r);
    void io_resources(uint32_t s, bool out);
    void io_sizes(uint32_t s);
    bool lower(uint32_t s, Module& m);
    bool run(const AttribBinding* binds, size_t nb, const AttribBinding* frag, size_t nf, const Capture& cap);
    bool run_compute();
    bool shared_resources();
};

// Whether two declarations of a uniform give it and its members the same precision (GLSL ES 3.00 section 4.3.5)
bool same_precision(const Shader& a, const Type& ta, uint8_t pa, const Shader& b, const Type& tb, uint8_t pb) {
    if (ta.base != Base::kStruct) return pa == pb;
    const Struct &sa = a.structs[ta.strct], &sb = b.structs[tb.strct];
    for (uint32_t i = 0; i < sa.count; ++i) {
        const Member &ma = a.members[sa.first + i], &mb = b.members[sb.first + i];
        if (!same_precision(a, ma.type, ma.prec, b, mb.type, mb.prec)) return false;
    }
    return true;
}

// Uniforms declared in two stages and varyings of consecutive ones must agree in type whether used or not
// (GLSL 1.10 sections 4.3.5, 4.3.6)
void Linker::check_globals() {
    for (uint32_t s1 : stages())
        for (uint32_t s0 : stages()) {
            if (s0 >= s1) break;
            const Shader &a = st(s0), &b = st(s1);
            for (uint32_t i = b.prelude_syms; i < b.syms.size(); ++i) {
                const Symbol& f = b.syms[i];
                if (!(f.flags & kSymGlobal) || f.qual != Qual::kUniform) continue;
                const char* nm = b.names.str(f.name);
                const uint32_t v = find_sym(a, nm);
                if (v == kNone || a.syms[v].qual != f.qual) continue;
                const Symbol& o = a.syms[v];
                if ((o.block != kNone && o.memb == kNone) || (f.block != kNone && f.memb == kNone)) continue; // instance names are local
                if ((o.block == kNone) != (f.block == kNone)) {
                    error("uniform '", nm, "' is a uniform block member in only one shader");
                    continue;
                }
                if (f.block != kNone) continue; // uniform_blocks()
                if (!same_struct_types(a, o.type, b, f.type)) error_pair("uniform '", nm, "' declared with different types in the ", s0, s1);
                else if (a.es3 && b.es3 && i >= b.prelude_syms && !same_precision(a, o.type, o.prec, b, f.type, f.prec))
                    error_pair("uniform '", nm, "' declared with different precisions in the ", s0, s1);
                if (o.binding != f.binding && o.binding != kNone && f.binding != kNone)
                    error_pair("uniform '", nm, "' has different explicit bindings in the ", s0, s1);
                if (o.format != f.format || o.offset != f.offset || o.mem != f.mem)
                    error_pair("uniform '", nm, "' has different qualifiers in the ", s0, s1);
            }
        }
    for (uint32_t s : stages())
        if (next(s) != kNone) match_stages(s, next(s));
    // GLSL 1.10 section 7.1: a well-formed vertex shader writes gl_Position (a link error before GLSL 1.40)
    const uint32_t pos = find_sym(vs, "gl_Position");
    if (!vs.es && !vs.v140() && (pos == kNone || !(use[0][pos].flags & kSymWritten))) error("vertex shader does not write gl_Position");
}

// Declarations of the outputs of stage a and the inputs of stage b
void Linker::match_stages(uint32_t a, uint32_t b) {
    const Shader &pr = st(a), &co = st(b);
    for (uint32_t i = co.prelude_syms; i < co.syms.size(); ++i) {
        const Symbol& f = co.syms[i];
        if (!(f.flags & kSymGlobal) || (f.qual != in_qual(co.stage) && f.qual != Qual::kPatchIn)) continue;
        const char* nm = co.names.str(f.name);
        const uint32_t v = match_out(pr, co, i);
        if (v != kNone && !same_struct_types(pr, in_type(pr.syms[v]), co, in_type(f), f.loc != kNone))
            error_pair("varying '", nm, "' has different types in the ", a, b);
    }
    if (vertex_arrays(co.stage) && !(pr.flags & kShFixedFunction)) { // gl_PerVertex (GLSL 4.10 section 7.1)
        const uint32_t o = pr.per_vertex[0], i = co.per_vertex[1];
        if (o && i ? o != i : (o && co.per_vertex_bare[1]) || (i && pr.per_vertex_bare[0]))
            error_pair("gl_PerVertex ", "", "redeclared differently in the ", a, b);
        else if (separable && ((pr.v150() && !pr.es3 && pr.per_vertex_bare[0]) || (co.v150() && !co.es3 && co.per_vertex_bare[1])))
            error("gl_PerVertex must be redeclared in separable programs before its members are used");
    }
    for (const IoBlock& x : co.io_blocks) {
        if ((x.qual != in_qual(co.stage) && x.qual != Qual::kPatchIn) || x.first < co.prelude_syms) continue;
        const Qual from = x.qual == Qual::kPatchIn ? Qual::kPatchOut : out_qual(pr.stage);
        for (const IoBlock& y : pr.io_blocks) {
            if (y.qual != from || y.first < pr.prelude_syms || !str_eq(co.names.str(x.name), pr.names.str(y.name))) continue;
            bool same = x.count == y.count && (vertex_qual(y.qual) ? y.arr.elem() : y.arr) == (vertex_qual(x.qual) ? x.arr.elem() : x.arr);
            for (uint32_t k = 0; same && k < x.count; ++k)
                same = str_eq(co.names.str(co.syms[x.first + k].name), pr.names.str(pr.syms[y.first + k].name));
            if (!same) error_pair("interface block '", co.names.str(x.name), "' declared differently in the ", a, b);
        }
    }
}

// Locations of a uniform: one for each element of each structure member that is no structure itself
uint32_t Linker::leaves(const Shader& sh, const Type& t) const {
    uint32_t n = 1;
    if (t.base == Base::kStruct) {
        const Struct& sd = sh.structs[t.strct];
        n = 0;
        for (uint32_t k = 0; k < sd.count; ++k) n += leaves(sh, sh.members[sd.first + k].type);
    }
    const uint64_t all = uint64_t{n} * t.count();
    return all < kNone ? static_cast<uint32_t>(all) : kNone - 1u;
}

uint32_t Linker::explicit_loc(const char* name) const {
    for (const LocDecl& d : loc_decls)
        if (str_eq(d.name, name)) return d.loc;
    return kNone;
}

// layout(binding) of a sampler in any stage
uint32_t Linker::explicit_binding(const char* name) {
    uint32_t b = kNone;
    for (uint32_t s : stages()) {
        const Shader& sh = st(s);
        for (uint32_t i = sh.prelude_syms; i < sh.syms.size(); ++i) {
            const Symbol& sy = sh.syms[i];
            if (sy.qual != Qual::kUniform || sy.binding == kNone || !(sy.flags & kSymGlobal) || !str_eq(sh.names.str(sy.name), name)) continue;
            b = sy.binding;
        }
    }
    return b;
}

// Declared locations belong to one uniform each, whether used or not (GL_ARB_explicit_uniform_location)
void Linker::reserve_locations() {
    for (uint32_t s : stages()) {
        const Shader& sh = st(s);
        for (uint32_t i = sh.prelude_syms; i < sh.syms.size(); ++i) {
            const Symbol& sy = sh.syms[i];
            if (!(sy.flags & kSymGlobal) || sy.qual != Qual::kUniform || sy.block != kNone || sy.loc == kNone || sy.sub != kNone) continue;
            const char* nm = sh.names.str(sy.name);
            Type t = sy.type;
            if (t.arr() && t.unsized()) t = t.with_length(static_cast<int32_t>(active_size(t, use[s][i], 1)));
            const LocDecl d{nm, sy.loc, leaves(sh, t)};
            const uint32_t same = explicit_loc(nm);
            if (same != kNone && same != d.loc) error("uniform '", nm, "' has different explicit locations");
            if (d.loc >= vs.opt.max_uniform_locations || d.count > vs.opt.max_uniform_locations - d.loc)
                error("uniform '", nm, "' exceeds GL_MAX_UNIFORM_LOCATIONS");
            for (const LocDecl& o : loc_decls)
                if (!str_eq(o.name, nm) && d.loc < o.loc + o.count && o.loc < d.loc + d.count)
                    return error("uniform '", nm, "' overlaps the location of another uniform");
            if (!ok) return;
            if (!loc_decls.push(d)) return error("out of memory");
        }
    }
}

// Table of all locations: the declared ones, then every other uniform in the first range that is free
void Linker::assign_locations() {
    auto grow = [&](uint32_t n) { // new entries are unused locations
        if (n > p.locations.size() && !p.locations.resize(n)) error("out of memory");
        return ok;
    };
    auto place = [&](uint32_t i) {
        Uniform& u = p.uniforms[i];
        if (!grow(u.location + u.array)) return;
        for (uint32_t k = 0; k < u.array; ++k) p.locations[u.location + k] = {i, k};
    };
    for (const LocDecl& d : loc_decls) {
        if (!grow(d.loc + d.count)) return;
        for (uint32_t k = 0; k < d.count; ++k) p.locations[d.loc + k].uniform = kInactiveUniform;
    }
    for (uint32_t i = 0; i < p.uniforms.size() && ok; ++i)
        if (p.uniforms[i].location != kNoSlot && !p.uniforms[i].subroutine) place(i);
    // First location from at on with n unused ones
    auto fit = [&](uint32_t at, uint32_t n) {
        uint32_t end = at;
        for (; end < p.locations.size() && end - at < n; ++end)
            if (p.locations[end].uniform != kNoSlot) at = end + 1u;
        return at;
    };
    uint32_t next = 0;
    for (uint32_t i = 0; i < p.uniforms.size() && ok; ++i) {
        Uniform& u = p.uniforms[i];
        if (u.location != kNoSlot || u.builtin || u.subroutine || u.block != kNoSlot || u.counter != kNoSlot) continue;
        uint32_t at = fit(next, u.array);
        if (at + u.array > vs.opt.max_uniform_locations) at = fit(0, u.array); // gaps passed over before
        if (at + u.array > vs.opt.max_uniform_locations) return error("too many uniform locations");
        u.location = at, next = at + u.array;
        place(i);
    }
}

void Linker::gather_uniforms() {
    for (uint32_t s : stages()) {
        const Shader& sh = st(s);
        for (uint32_t i = 0; i < sh.syms.size(); ++i) {
            const Symbol& sy = sh.syms[i];
            if (sy.qual != Qual::kUniform || sy.block != kNone || !(use[s][i].flags & kSymUsed)) continue;
            const char* nm = sh.names.str(sy.name);
            UniSym* u = nullptr;
            for (UniSym& x : unis) {
                const uint32_t o = x.first();
                if (str_eq(x.sh[o]->names.str(x.sh[o]->syms[x.sym[o]].name), nm)) u = &x;
            }
            if (!u) {
                UniSym n;
                n.type = sy.type;
                unis.push(n);
                u = &unis.back();
            } else {
                const uint32_t o = u->first();
                const Symbol& other = u->sh[o]->syms[u->sym[o]];
                if (!same_struct_types(*u->sh[o], other.type, sh, sy.type)) continue; // reported by check_globals()
            }
            u->sh[s] = &sh, u->sym[s] = i, u->stages |= static_cast<uint8_t>(1u << s);
        }
    }
    // The initializer of any stage's declaration, used or not, sets the link time value (GLSL 1.20 section 4.3.5)
    for (uint32_t s : stages()) {
        const Shader& sh = st(s);
        for (uint32_t i = 0; i < sh.syms.size(); ++i) {
            const Symbol& sy = sh.syms[i];
            if (sy.qual != Qual::kUniform || sy.value == kNone) continue;
            const char* nm = sh.names.str(sy.name);
            for (UniSym& u : unis) {
                const uint32_t o = u.first();
                if (!str_eq(u.sh[o]->names.str(u.sh[o]->syms[u.sym[o]].name), nm)) continue;
                if (!same_struct_types(*u.sh[o], u.sh[o]->syms[u.sym[o]].type, sh, sy.type)) {
                    error_pair("uniform '", nm, "' declared with different types in the ", o, s);
                } else if (u.init_sh) {
                    const uint32_t n = comps(sh, sy.type), a = u.init_sh->syms[u.init_sym].value;
                    for (uint32_t k = 0; k < n; ++k)
                        if (u.init_sh->consts[a + k] != sh.consts[sy.value + k]) {
                            error_pair("uniform '", nm, "' initialized differently in the ", stage_of(u.init_sh), s);
                            break;
                        }
                } else {
                    u.init_sh = &sh, u.init_sym = i;
                }
                break;
            }
        }
    }
}

// Active type of u: arrays trimmed to the active size
static Type active_type(const UniSym& u) {
    Type t = u.type;
    if (t.arr()) t = t.with_length(static_cast<int32_t>(u.size));
    return t;
}

// Slots of stage s: arrays, matrices, structs and vec4s take whole slots in uniform order, then the
// other scalars and vectors share slots, largest first, each in the fullest slot it fits (best fit).
// Returns the slot count.
uint32_t Linker::pack_uniforms(uint32_t s) {
    uint32_t next = 0;
    auto packed = [&](const UniSym& u) {
        const Type& t = u.type;
        return !t.arr() && t.basic() && t.cols == 1 && t.rows < 4;
    };
    for (UniSym& u : unis) {
        if (u.sym[s] == kNone || packed(u)) continue;
        const uint32_t o = u.first();
        const uint32_t ns = slots(*u.sh[o], active_type(u));
        if (ns) u.slot[s] = next, next += ns;
    }
    Vec<uint32_t> open[3]; // slots with 1, 2 or 3 free trailing components
    for (uint8_t n = 3; n >= 1; --n)
        for (UniSym& u : unis) {
            if (u.sym[s] == kNone || !packed(u) || u.type.rows != n) continue;
            uint8_t f = n;
            while (f <= 3 && open[f - 1].empty()) ++f;
            if (f <= 3) {
                u.slot[s] = open[f - 1].back();
                open[f - 1].pop();
            } else {
                u.slot[s] = next++, f = 4;
            }
            u.comp[s] = static_cast<uint8_t>(4 - f);
            if (f > n) open[f - n - 1].push(u.slot[s]);
        }
    for (uint32_t f = 1; f <= 3; ++f)
        if (!open[f - 1].empty()) p.spare[s] = open[f - 1].back() * 4 + 4 - f;
    return next;
}

void Linker::layout_uniforms() {
    uint32_t nsamp = 0, ssamp[kLinkStages] = {}, nimg = 0, simg[kLinkStages] = {};
    for (UniSym& u : unis) {
        uint32_t size = 0;
        for (uint32_t s : stages()) {
            if (u.sym[s] == kNone) continue;
            const uint32_t dflt = 1;
            const uint32_t a = active_size(u.type, use[s][u.sym[s]], dflt);
            if (a > size) size = a;
        }
        u.size = size;
        const uint32_t o = u.first();
        const uint32_t nsm = samplers(*u.sh[o], active_type(u));
        if (nsm) {
            const bool img = u.type.base == Base::kImage;
            uint32_t &all = img ? nimg : nsamp, *own = img ? simg : ssamp;
            u.samp = all, all += nsm;
            for (uint32_t s : stages())
                if (u.unit[s] = own[s]; u.stages & (1u << s)) own[s] += nsm;
        }
    }
    const Options& opt = vs.opt;
    for (uint32_t s : stages()) {
        uint32_t n = pack_uniforms(s);
        if ((st(s).flags & kShTexOffset) && ssamp[s]) p.sampler_lod[s] = n, n += ssamp[s];
        if ((st(s).flags & kShBufLength) && sbufs[s]) p.sbuf_size[s] = n, n += (sbufs[s] + 3) / 4;
        if ((st(s).flags & kShImageSize) && simg[s]) p.image_size[s] = n, n += simg[s];
        if ((st(s).flags & kShTexSamples) && ssamp[s]) p.tex_samples[s] = n, n += (ssamp[s] + 3) / 4;
        if (simg[s] > opt.max_images[kind(s)]) error("too many images in the ", stage_name(s), " shader");
        p.uniform_vec4s[s] = n;
        if (n > opt.max_uniform_vec4s) {
            Str m;
            m << n << " uniform vec4 slots used in the " << stage_name(s) << " shader, limit is "
              << opt.max_uniform_vec4s;
            error("too many uniforms: ", m.c_str());
        }
        p.defaults[s].resize(static_cast<size_t>(n) * 4);
    }
    for (UniSym& u : unis)
        for (uint32_t s : stages())
            if (u.sym[s] != kNone) {
                SymLink& l = links[s][u.sym[s]];
                l.slot = u.slot[s], l.samp = u.unit[s], l.size = u.size, l.packed = false, l.comp = u.comp[s];
            }
    if (nimg > opt.max_combined_images) error("too many images in the program");
    p.images.resize(nimg);
    if (nsamp > opt.max_combined_texture_units) error("too many samplers in the program");
    const uint32_t units[kLinkStages] = {p.compute ? opt.max_compute_texture_units : opt.max_vertex_texture_units, opt.max_texture_image_units,
                                         opt.max_geometry_texture_units, opt.max_control_texture_units, opt.max_eval_texture_units};
    for (uint32_t s : stages())
        if (ssamp[s] > units[s]) error("too many samplers in the ", stage_name(s), " shader");
    p.samplers.resize(nsamp);
    for (const UniSym& u : unis) {
        const uint32_t o = u.first();
        Str name;
        name << u.sh[o]->names.str(u.sh[o]->syms[u.sym[o]].name);
        const Symbol& y = u.sh[o]->syms[u.sym[o]];
        next_loc = y.sub != kNone ? y.loc : explicit_loc(name.c_str());
        flatten(u, active_type(u), name, u.slot, u.samp, u.size, true);
        defaults(u);
    }
}

void Linker::flatten(const UniSym& u, const Type& t, Str& name, const StageWords& slot, uint32_t samp, uint32_t n, bool top) {
    const uint32_t o = u.first();
    const Shader& sh = *u.sh[o];
    const Type e = t.elem();
    if (t.dims() > 1) { // arrays of arrays: one uniform per innermost array, named by the outer indices
        const size_t m0 = name.v.size();
        const uint32_t ns = slots(sh, e), np = samplers(sh, e), len = top ? n : static_cast<uint32_t>(t.length());
        for (uint32_t i = 0; i < len; ++i) {
            StageWords ms;
            for (uint32_t s : stages()) ms[s] = slot[s] == kNone ? kNone : slot[s] + i * ns;
            name << '[' << i << ']';
            // Atomic counters take the place of the sampler index for their offset
            flatten(u, e, name, ms, e.base == Base::kAtomic ? (samp == kNone ? 0 : samp) + i * e.count() * 4 : samp + i * np, 0, false);
            name.v.resize(m0);
        }
        return;
    }
    const uint32_t cnt = t.arr() ? (top ? n : static_cast<uint32_t>(t.array)) : 1;
    const size_t mark = name.v.size();
    if (e.base == Base::kStruct) {
        for (uint32_t i = 0; i < cnt; ++i) {
            if (t.arr()) name << '[' << i << ']';
            const size_t m2 = name.v.size();
            StageWords ms;
            uint32_t mp = samp + i * samplers(sh, e);
            for (uint32_t s : stages()) ms[s] = slot[s] == kNone ? kNone : slot[s] + i * slots(sh, e);
            const Struct& sd = sh.structs[e.strct];
            for (uint32_t k = 0; k < sd.count; ++k) {
                const Member& mb = sh.members[sd.first + k];
                name << '.' << sh.names.str(mb.name);
                flatten(u, mb.type, name, ms, mp, 0, false);
                for (uint32_t s : stages())
                    if (ms[s] != kNone) ms[s] += slots(sh, mb.type);
                mp += samplers(sh, mb.type);
                name.v.resize(m2);
            }
            name.v.resize(mark);
        }
        return;
    }
    Uniform un;
    un.name = add_str(name.c_str());
    un.type = gl_type(e);
    un.array = cnt, un.is_array = t.arr();
    un.cols = e.cols, un.rows = e.rows;
    un.stages = u.stages;
    un.builtin = (sh.syms[u.sym[o]].flags & kSymBuiltin) != 0, un.draw_param = sh.syms[u.sym[o]].bi == Bi::kDrawParam;
    un.has_init = u.init_sh != nullptr, un.subroutine = sh.syms[u.sym[o]].sub != kNone;
    if (next_loc != kNone) un.location = next_loc, next_loc += cnt;
    if (e.base == Base::kAtomic) {
        const Symbol& y = sh.syms[u.sym[o]];
        for (uint32_t k = 0; k < p.counters.size(); ++k)
            if (p.counters[k].binding == y.binding) un.counter = k;
        un.block_offset = y.offset + (samp == kNone ? 0 : samp), un.array_stride = t.arr() ? 4 : 0;
        un.location = kNoSlot;
        p.uniforms.push(un);
        return;
    }
    if (e.base == Base::kImage) {
        un.binding = explicit_binding(sh.names.str(sh.syms[u.sym[o]].name));
        if (un.binding != kNone) un.binding += samp - u.samp;
        un.image = samp;
        for (uint32_t i = 0; i < cnt && samp + i < p.images.size(); ++i) {
            ImageUnit& iu = p.images[samp + i];
            iu.uniform = static_cast<uint32_t>(p.uniforms.size()), iu.element = i, iu.stages = u.stages;
            iu.ms = e.samp == Samp::k2DMS || e.samp == Samp::k2DMSArray;
            for (uint32_t s : stages())
                if (u.stages & (1u << s)) iu.unit[s] = static_cast<uint8_t>(u.unit[s] + samp + i - u.samp);
        }
        p.uniforms.push(un);
        return;
    }
    if (e.base == Base::kSampler) {
        un.binding = explicit_binding(sh.names.str(sh.syms[u.sym[o]].name));
        if (un.binding != kNone) un.binding += samp - u.samp;
    }
    if (e.base == Base::kSampler) {
        un.sampler = samp;
        un.rows = un.cols = 1;
        for (uint32_t i = 0; i < cnt; ++i)
            if (samp + i < p.samplers.size()) {
                SamplerUnit& su = p.samplers[samp + i];
                su = {static_cast<uint32_t>(p.uniforms.size()), i, samp_target(e.samp), u.stages, samp_ret(e.ret), e.samp == Samp::kBuffer};
                for (uint32_t s : stages())
                    if (u.stages & (1u << s)) su.unit[s] = static_cast<uint8_t>(u.unit[s] + samp + i - u.samp);
            }
    } else {
        for (uint32_t s : stages())
            if (slot[s] != kNone) un.offset[s] = slot[s] * 4 + (top ? u.comp[s] : 0u);
    }
    p.uniforms.push(un);
}

void Linker::defaults(const UniSym& u) {
    if (!u.init_sh) return;
    const Shader& sh = *u.init_sh;
    const Symbol& sy = sh.syms[u.init_sym];
    Vec<SlotDesc> sl;
    slot_list(sh, sy.type, sl);
    const uint32_t ns = slots(sh, active_type(u));
    for (uint32_t s : stages()) {
        if (u.slot[s] == kNone) continue;
        const uint32_t base = u.slot[s] * 4 + u.comp[s];
        for (uint32_t k = 0; k < sl.size() && k < ns; ++k)
            for (uint8_t c = 0; c < sl[k].n; ++c) p.defaults[s][base + k * 4 + c] = sh.consts[sy.value + sl[k].comp + c];
    }
}

void Linker::block_uniforms(Vec<Uniform>& to, const Shader& sh, const Type& t, Str& name, uint32_t off, bool rowm, bool tight, uint32_t block, uint8_t stages) {
    const Type e = t.elem();
    const Std140 l = std140(sh, t, rowm, tight);
    const size_t mark = name.v.size();
    if (t.dims() > 1) { // arrays of arrays: the outer stride is the size of the inner array
        const uint32_t stride = std140_stride(sh, t, rowm, tight);
        for (uint32_t i = 0; i < static_cast<uint32_t>(t.length()); ++i) {
            name << '[' << i << ']';
            block_uniforms(to, sh, e, name, off + i * stride, rowm, tight, block, stages);
            name.v.resize(mark);
        }
        return;
    }
    if (e.base == Base::kStruct) {
        const Struct& sd = sh.structs[e.strct];
        for (uint32_t i = 0; i < (t.arr() ? static_cast<uint32_t>(t.array) : 1); ++i) {
            if (t.arr()) name << '[' << i << ']';
            const size_t m2 = name.v.size();
            for (uint32_t k = 0; k < sd.count; ++k) {
                const Member& mb = sh.members[sd.first + k];
                name << '.' << sh.names.str(mb.name);
                block_uniforms(to, sh, mb.type, name, off + i * l.stride + std140_offset(sh, sd, k, rowm, tight), rowm || mb.row_major, tight, block, stages);
                name.v.resize(m2);
            }
            name.v.resize(mark);
        }
        return;
    }
    Uniform un;
    un.name = add_str(name.c_str());
    un.type = gl_type(e), un.cols = e.cols, un.rows = e.rows;
    un.array = t.array > 0 ? static_cast<uint32_t>(t.array) : 1, un.is_array = t.arr(), un.unsized = t.unsized();
    un.stages = stages;
    un.block = block, un.block_offset = off, un.array_stride = l.stride, un.top_size = top_size, un.top_stride = top_stride;
    if (e.cols > 1) un.matrix_stride = std140_matrix(e, rowm, tight), un.row_major = rowm;
    to.push(un);
}

// Blocks are active whether used or not; one declared in both stages has to match. buf: storage blocks
void Linker::blocks(bool buf) {
    const uint32_t first = buf ? 0 : 1; // constant buffer 0 holds the other uniforms
    uint32_t next[kLinkStages] = {}, total = 0;
    const char* kind_name = buf ? "shader storage block '" : "uniform block '";
    for (uint32_t s : stages()) {
        const Shader& sh = st(s);
        next[s] = first;
        if (!block_at[s].resize(sh.blocks.size())) return error("out of memory");
        for (uint32_t i = 0; i < sh.blocks.size(); ++i) {
            const Block& b = sh.blocks[i];
            if (b.storage != buf) continue;
            const char* nm = sh.names.str(b.name);
            const uint32_t n = b.arr.count();
            uint32_t at = kNone;
            for (uint32_t e : stages()) {
                if (e >= s) break;
                const Shader& os = st(e);
                for (uint32_t k = 0; k < os.blocks.size(); ++k) {
                    const Block& o = os.blocks[k];
                    if (o.storage != buf || !str_eq(os.names.str(o.name), nm)) continue;
                    if (o.packing != b.packing || o.arr != b.arr || o.instance != b.instance ||
                        !same_struct_types(os, mk_struct(o.strct), sh, mk_struct(b.strct)))
                        return error_pair(kind_name, nm, "' declared differently in the ", e, s);
                    at = block_at[e][k];
                    if (o.binding != kNone && b.binding != kNone && o.binding != b.binding)
                        return error(kind_name, nm, "' has different explicit bindings");
                }
            }
            const Struct& sd = sh.structs[b.strct];
            const uint32_t size = std140_offset(sh, sd, sd.count, false, b.tight());
            if (size > (buf ? sh.opt.max_storage_block_size : sh.opt.max_block_size))
                error(kind_name, nm, buf ? "' is larger than GL_MAX_SHADER_STORAGE_BLOCK_SIZE" : "' is larger than GL_MAX_UNIFORM_BLOCK_SIZE");
            if (at == kNone) {
                at = static_cast<uint32_t>(buf ? p.storage.size() : p.blocks.size());
                // a block later stages declare too is listed with the members of this declaration
                uint8_t in = 0;
                for (uint32_t e : stages())
                    for (const Block& o : st(e).blocks)
                        if (e >= s && o.storage == buf && str_eq(st(e).names.str(o.name), nm)) in |= static_cast<uint8_t>(1u << e);
                for (uint32_t k = 0; k < n; ++k) {
                    Str name;
                    name << nm;
                    for (uint32_t i = 0, r = k, w = n; i < b.arr.dims(); ++i) { // k by dimensions, outermost first
                        w /= static_cast<uint32_t>(b.arr.dim(i));
                        name << '[' << r / w << ']';
                        r %= w;
                    }
                    if (buf) {
                        StorageBlock u;
                        u.name = add_str(name.c_str()), u.size = size, u.stages = in;
                        p.storage.push(u);
                        continue;
                    }
                    UniformBlock u;
                    u.name = add_str(name.c_str()), u.size = size, u.stages = in;
                    p.blocks.push(u);
                }
                for (uint32_t k = 0; k < sd.count; ++k) {
                    const Member& mb = sh.members[sd.first + k];
                    Str name;
                    if (b.instance) name << nm << '.';
                    name << sh.names.str(mb.name);
                    Type t = mb.type;
                    top_size = 1, top_stride = 0;
                    if (buf && t.arr() && (t.dims() > 1 || t.base == Base::kStruct)) { // only the first element is listed
                        top_size = t.unsized() ? 0 : static_cast<uint32_t>(t.length());
                        top_stride = std140_stride(sh, t, mb.row_major, b.tight());
                        t = t.elem();
                        name << "[0]";
                    }
                    block_uniforms(buf ? p.buffer_vars : p.uniforms, sh, t, name, std140_offset(sh, sd, k, false, b.tight()), mb.row_major, b.tight(), at, in);
                    top_size = 1, top_stride = 0;
                }
            }
            block_at[s][i] = at;
            if (p.blocks.failed() || p.storage.failed() || at + n > (buf ? p.storage.size() : p.blocks.size())) return error("out of memory");
            if (next[s] + n > 0xff) return error("too many blocks in the ", stage_name(s), " shader");
            for (uint32_t k = 0; k < n; ++k) {
                uint32_t& bind = buf ? p.storage[at + k].binding : p.blocks[at + k].binding;
                if (b.binding != kNone) bind = b.binding + k;
                if (buf) p.storage[at + k].slot[s] = static_cast<uint8_t>(next[s] + k);
                else p.blocks[at + k].cbuf[s] = static_cast<uint16_t>(next[s] + k);
            }
            for (uint32_t y = 0; y < sh.syms.size(); ++y) {
                if (sh.syms[y].block != i) continue;
                if (buf) links[s][y].sbuf = next[s];
                else links[s][y].cbuf = static_cast<uint16_t>(next[s]);
            }
            next[s] += n, total += n;
        }
        if (buf) sbufs[s] = next[s];
        if (next[s] - first > (buf ? sh.opt.max_storage_blocks[kind(s)] : sh.opt.max_stage_blocks))
            error(buf ? "too many shader storage blocks in the " : "too many uniform blocks in the ", stage_name(s), " shader");
    }
    if (total > (buf ? vs.opt.max_combined_storage_blocks : combined_blocks(vs.opt)))
        error(buf ? "too many shader storage blocks in the program" : "too many uniform blocks in the program");
}

// Atomic counters live in the storage buffers after those of the blocks, one for every binding a stage uses
void Linker::counters() {
    struct Range {
        uint32_t binding, at, end;
    };
    Vec<Range> used;
    uint32_t all = 0, all_bufs = 0;
    for (const UniSym& u : unis) {
        if (u.type.base != Base::kAtomic) continue;
        const uint32_t o = u.first();
        const Symbol& y = u.sh[o]->syms[u.sym[o]];
        const uint32_t end = y.offset + y.type.count() * 4;
        for (const Range& r : used)
            if (r.binding == y.binding && y.offset < r.end && r.at < end) return error("atomic counter '", u.sh[o]->names.str(y.name), "' overlaps another one");
        used.push({y.binding, y.offset, end});
        uint32_t b = 0;
        while (b < p.counters.size() && p.counters[b].binding != y.binding) ++b;
        if (b == p.counters.size()) {
            StorageBlock n;
            n.binding = y.binding;
            if (!p.counters.push(n)) return error("out of memory");
        }
        StorageBlock& c = p.counters[b];
        c.stages |= u.stages, c.size = end > c.size ? end : c.size;
    }
    const Options& opt = vs.opt;
    for (uint32_t s : stages()) {
        uint32_t n = 0, bufs = 0;
        for (StorageBlock& c : p.counters)
            if (c.stages >> s & 1u) c.slot[s] = static_cast<uint8_t>(sbufs[s] + bufs++);
        for (const UniSym& u : unis) {
            if (u.type.base != Base::kAtomic || u.sym[s] == kNone) continue;
            const Symbol& y = u.sh[s]->syms[u.sym[s]];
            n += y.type.count();
            for (const StorageBlock& c : p.counters)
                if (c.binding == y.binding) links[s][u.sym[s]].sbuf = c.slot[s];
        }
        if (n > opt.max_counters[kind(s)]) error("too many atomic counters in the ", stage_name(s), " shader");
        if (bufs > opt.max_counter_buffers[kind(s)]) error("too many atomic counter buffers in the ", stage_name(s), " shader");
        sbufs[s] += bufs, all += n, all_bufs += bufs;
    }
    if (all > opt.max_combined_counters || all_bufs > opt.max_combined_counter_buffers) error("too many atomic counters in the program");
}

// Subroutines of stage s and the uniforms that select them; locations as in assign_locations()
void Linker::subroutines(uint32_t s) {
    const Shader& sh = st(s);
    struct Range { uint32_t at, n; };
    Vec<Range> taken;
    for (uint32_t i = sh.prelude_syms; i < sh.syms.size(); ++i) {
        const Symbol& y = sh.syms[i];
        if (y.sub == kNone || y.loc == kNone) continue;
        const Type t = y.type.unsized() ? y.type.with_length(static_cast<int32_t>(active_size(y.type, use[s][i], 1))) : y.type;
        const Range r{y.loc, t.count()};
        for (const Range& o : taken)
            if (r.at < o.at + o.n && o.at < r.at + r.n) return error("subroutine uniforms with overlapping locations in the ", stage_name(s), " shader");
        taken.push(r);
    }
    Vec<uint32_t> at; // subroutine of every index
    for (uint32_t f = 0; f < sh.fns.size(); ++f) {
        const uint32_t k = sh.fns[f].index;
        if (!sh.fns[f].nsub) continue;
        while (at.size() <= k)
            if (!at.push(kNone)) return error("out of memory");
        at[k] = f;
    }
    for (uint32_t f : at)
        if (f != kNone) p.subroutines.push({add_str(sh.names.str(sh.fns[f].name)), sh.fns[f].index, static_cast<uint8_t>(s)});
    const uint32_t first = static_cast<uint32_t>(p.sub_uniforms.size());
    for (uint32_t i = 0; i < p.uniforms.size(); ++i) {
        Uniform& u = p.uniforms[i];
        if (!u.subroutine || !(u.stages >> s & 1u)) continue;
        SubUniform x;
        const char* nm = p.str(u.name);
        for (uint32_t k = 0; nm[k]; ++k)
            if (nm[k] == ' ') x.name = u.name + k + 1;
        x.uniform = i, x.location = u.location, x.array = u.array, x.is_array = u.is_array, x.stage = static_cast<uint8_t>(s);
        u.location = kNoSlot;
        uint32_t type = kNone;
        for (const UniSym& y : unis) {
            const char* whole = y.sym[s] == kNone ? "" : sh.names.str(sh.syms[y.sym[s]].name);
            if (*whole && starts_with(nm, whole)) {
                uint32_t k = 0;
                while (whole[k]) ++k;
                const char end = nm[k];
                if (!end || end == '[') type = sh.syms[y.sym[s]].sub;
            }
        }
        x.compat = static_cast<uint32_t>(p.sub_compat.size());
        for (uint32_t f : at)
            for (uint32_t k = 0; f != kNone && k < sh.fns[f].nsub; ++k)
                if (sh.lists[sh.fns[f].sub + k] == type) {
                    p.sub_compat.push(sh.fns[f].index), ++x.ncompat;
                    break;
                }
        if (!x.ncompat) return error("subroutine uniform '", p.str(x.name), "' has no compatible subroutine");
        for (uint32_t k = 0; k < u.array; ++k) p.defaults[s][u.offset[s] + k * 4] = p.sub_compat[x.compat];
        p.sub_uniforms.push(x);
    }
    for (uint32_t i = first; i < p.sub_uniforms.size(); ++i) {
        SubUniform& x = p.sub_uniforms[i];
        if (x.location == kNoSlot) {
            x.location = 0;
            for (bool moved = true; moved;) {
                moved = false;
                for (const Range& o : taken)
                    if (x.location < o.at + o.n && o.at < x.location + x.array) x.location = o.at + o.n, moved = true;
            }
            taken.push({x.location, x.array});
        }
        if (x.location + x.array > sh.opt.max_subroutine_locations) return error("too many subroutine uniforms in the ", stage_name(s), " shader");
    }
    if (taken.failed() || p.subroutines.failed() || p.sub_uniforms.failed() || p.sub_compat.failed()) error("out of memory");
}

// Uniforms read only by the stand-ins for fixed-function stages follow the ones applications see
void Linker::list_active() {
    uint32_t own = 0;
    for (uint32_t s : stages()) own |= st(s).flags & kShFixedFunction ? 0u : 1u << s;
    Vec<Uniform> all;
    Vec<uint32_t> at;
    if (!all.copy_from(p.uniforms) || !at.resize(all.size())) return error("out of memory");
    uint32_t n = 0;
    for (uint32_t pass = 0; pass < 2; ++pass) {
        for (uint32_t i = 0; i < all.size(); ++i)
            if (((all[i].stages & own) && !all[i].draw_param && !all[i].subroutine) ? !pass : pass) p.uniforms[at[i] = n++] = all[i];
        if (!pass) p.active_uniforms = n;
    }
    for (SamplerUnit& s : p.samplers) s.uniform = at[s.uniform];
    for (ImageUnit& i : p.images) i.uniform = at[i.uniform];
}

// Packs the components of all varyings with the same interpolation side by side; returns the slots after them
uint32_t Linker::pack_varyings(uint32_t a, uint32_t b, uint32_t first) {
    const Shader &pr = st(a), &co = st(b);
    constexpr uint16_t kClass = kSymInterp | kSymAux;
    auto in = [&](uint32_t i) { return links[b][i].slot != kNone && co.syms[i].bi == Bi::kNone && co.syms[i].qual == in_qual(co.stage); };
    Vec<uint16_t> classes;
    for (uint32_t i = 0; i < co.syms.size(); ++i) {
        const uint16_t c = co.syms[i].flags & kClass;
        bool known = !in(i);
        for (uint16_t k : classes) known |= k == c;
        if (!known) classes.push(c);
    }
    for (uint16_t c : classes) {
        uint32_t comp = first * 4;
        for (uint32_t i = 0; i < co.syms.size(); ++i) {
            if (!in(i) || (co.syms[i].flags & kClass) != c) continue;
            SymLink& v = links[a][match_out(pr, co, i)];
            v.slot = links[b][i].slot = comp, v.packed = links[b][i].packed = true;
            v.aligned = links[b][i].aligned = false;
            comp += comps(co, in_type(co.syms[i]));
        }
        first = (comp + 3) / 4;
    }
    // Captured varyings the next stage does not read
    uint32_t comp = first * 4;
    for (uint32_t i = 0; i < pr.syms.size(); ++i) {
        SymLink& v = links[a][i];
        if (v.slot == kNone || v.packed || pr.syms[i].bi != Bi::kNone || pr.syms[i].qual != Qual::kVarying) continue;
        v.slot = comp, v.packed = true;
        comp += comps(pr, pr.syms[i].type);
    }
    return (comp + 3) / 4;
}

// Inputs, and outputs, of a stage at the same location use different components alike (GLSL 4.40 section 4.4.1)
void Linker::aliasing(uint32_t s, Qual q) {
    const Shader& sh = st(s);
    Vec<LocUse> locs;
    for (uint32_t i = sh.prelude_syms; i < sh.syms.size() && ok; ++i) {
        const Symbol& y = sh.syms[i];
        const IoBlock* b = y.io_block != kNone ? &sh.io_blocks[y.io_block] : nullptr;
        if (y.loc == kNone || y.qual != q || (b && b->arr.arr() && !vertex_qual(q))) continue;
        const Type t = in_type(y), e = t.base_elem();
        const uint32_t n = t.arr() && t.array < 0 ? 1u : slots(sh, t);
        if (locs.size() < y.loc + n && !locs.resize(y.loc + n)) return error("out of memory");
        const uint8_t mask = static_cast<uint8_t>(e.base == Base::kStruct ? 15u : mask_n(e.rows) << first_comp(y));
        const Base base = e.base == Base::kUint ? Base::kInt : e.base; // both are integers
        for (uint32_t k = 0; k < n; ++k) {
            LocUse& l = locs[y.loc + k];
            if (l.mask & mask) return error("the location of '", sh.names.str(y.name), "' is used by another variable");
            if (l.mask && (l.base != base || l.interp != (y.flags & (kSymInterp | kSymAux))))
                return error("variables sharing the location of '", sh.names.str(y.name), "' differ in type or interpolation");
            l.mask |= mask, l.base = base, l.interp = y.flags & (kSymInterp | kSymAux);
        }
    }
}

// An input or output another program provides or reads
void Linker::expose(Vec<IoVar>& to, const Shader& sh, uint32_t sym, const SymLink& l, uint32_t n) {
    const Symbol& y = sh.syms[sym];
    to.push({add_str(sh.names.str(y.name)), y.loc, first_comp(y), l.slot, n, patch_qual(y.qual)});
}

void Linker::varyings() {
    for (uint32_t s : stages()) {
        const Stage k = st(s).stage;
        if (s) aliasing(s, in_qual(k));
        if (s != kLinkFragment) aliasing(s, out_qual(k)); // frag_outputs()
        if (k == Stage::kTessCtrl || k == Stage::kTessEval) aliasing(s, k == Stage::kTessCtrl ? Qual::kPatchOut : Qual::kPatchIn);
    }
    if (!ok) return;
    for (uint32_t a : stages()) {
        const uint32_t b = next(a);
        if (b == kNone) continue;
        connect(a, b, false);
        if (a == kLinkControl || b == kLinkEval) connect(a, b, true);
    }
    color_qualifiers();
}

// Shares slots between the variables without a location towards a tessellation stage, whole columns and vectors side by
// side; returns the slots after them
uint32_t Linker::pack_components(uint32_t a, uint32_t b, Qual from, Qual to) {
    struct Item {
        SymLink *out, *in;
        uint32_t n;
        uint8_t rows;
    };
    const Shader &pr = st(a), &co = st(b);
    Vec<Item> items;
    Vec<uint8_t> used; // components taken in every slot
    auto add = [&](SymLink* out, SymLink* in, const Shader& sh, const Symbol& s) {
        const Type t = in_type(s), e = t.base_elem();
        SymLink& l = out ? *out : *in;
        Item it{out, in, t.arr() && t.array < 0 ? l.size : slots(sh, t), e.base == Base::kStruct ? uint8_t{4} : e.rows};
        if (s.loc == kNone && s.bi == Bi::kNone) return void(items.push(it));
        if (s.bi != Bi::kNone) it.n = is_distance(s.bi) ? (l.size + 3) / 4 : 1, it.rows = 4;
        if (used.size() < l.slot + it.n && !used.resize(l.slot + it.n)) return error("out of memory");
        for (uint32_t k = 0; k < it.n; ++k) used[l.slot + k] |= static_cast<uint8_t>(mask_n(it.rows) << l.comp);
    };
    for (uint32_t i = 0; i < co.syms.size(); ++i)
        if (co.syms[i].qual == to && links[b][i].slot != kNone) {
            const uint32_t v = co.syms[i].bi == Bi::kNone ? match_out(pr, co, i) : kNone;
            add(v != kNone ? &links[a][v] : nullptr, &links[b][i], co, co.syms[i]);
        }
    for (uint32_t i = 0; i < pr.syms.size(); ++i) {
        bool known = pr.syms[i].qual != from || links[a][i].slot == kNone;
        for (const Item& it : items) known |= it.out == &links[a][i];
        if (!known) add(&links[a][i], nullptr, pr, pr.syms[i]);
    }
    for (uint8_t rows = 4; rows; --rows)
        for (const Item& it : items) {
            if (it.rows != rows) continue;
            uint32_t at = 0;
            uint8_t c = 0;
            auto fits = [&] {
                for (uint32_t k = 0; k < it.n; ++k)
                    if (at + k < used.size() && (used[at + k] & mask_n(rows) << c)) return false;
                return true;
            };
            while (!fits())
                if (++c + rows > 4) c = 0, ++at;
            if (used.size() < at + it.n && !used.resize(at + it.n)) return error("out of memory"), 0;
            for (uint32_t k = 0; k < it.n; ++k) used[at + k] |= static_cast<uint8_t>(mask_n(rows) << c);
            SymLink* const both[2] = {it.out, it.in};
            for (SymLink* l : both)
                if (l) l->slot = at, l->comp = c, l->packed = l->aligned = c != 0;
        }
    return static_cast<uint32_t>(used.size());
}

// Components of all the vertices a control shader outputs, and of the patch
void Linker::control_size() {
    uint32_t vertex = 0, patch = 0;
    for (const Io& o : p.tc.outputs)
        if (o.sem != Sem::kTessOuter && o.sem != Sem::kTessInner) (o.sem == Sem::kPatch ? patch : vertex) += static_cast<uint32_t>(__builtin_popcount(o.mask));
    if (vertex * p.tc.patch_vertices + patch > vs.opt.max_control_vec4s * 4) error("tessellation control shader exceeds gl_MaxTessControlTotalOutputComponents");
}

// Assigns the slots the outputs of stage a and the inputs of stage b share; patch: those of the patch
void Linker::connect(uint32_t a, uint32_t b, bool patch) {
    const Shader &pr = st(a), &co = st(b);
    const Qual from = patch ? Qual::kPatchOut : out_qual(pr.stage), to = patch ? Qual::kPatchIn : in_qual(co.stage);
    const bool cap = a == last() && !patch; // transform feedback records this stage
    const bool control = a == kLinkControl; // whose invocations read outputs whether the next stage does or not
    const uint32_t max = patch ? vs.opt.max_patch_vec4s : vs.opt.max_varying_vec4s;
    uint32_t next = 0;
    if (!patch) {
        distances(Bi::kClipDistance, a, b, next);
        distances(Bi::kCullDistance, a, b, next);
        for (const CapSym& c : caps)
            if (cap && c.sym != kNone && pr.syms[c.sym].bi == Bi::kClipVertex) links[a][c.sym].slot = next++;
        const uint32_t i = vertex_qual(to) ? find_bi(co, Bi::kClipVertex, to) : kNone, v = find_bi(pr, Bi::kClipVertex, from);
        const bool read = i != kNone && (use[b][i].flags & kSymUsed);
        if (v != kNone && (control ? use[a][v].flags & kSymUsed : read && (use[a][v].flags & kSymWritten))) {
            links[a][v].slot = next++;
            if (read) links[b][i].slot = links[a][v].slot;
        }
    }
    const uint32_t user = next;
    const bool open = open_out(a, b), open_b = open_in(a);
    auto is_in = [&](uint32_t i) { return co.syms[i].qual == to && co.syms[i].bi == Bi::kNone && (use[b][i].flags & kSymUsed); };
    auto is_out = [&](uint32_t i) {
        const Symbol& o = pr.syms[i];
        if (o.bi != Bi::kNone || o.qual != from || !(o.flags & kSymGlobal)) return false;
        if (control) return (use[a][i].flags & kSymUsed) != 0;
        for (const CapSym& c : caps)
            if (cap && c.sym == i) return true;
        return open && (o.flags & kSymWritten);
    };
    // Explicit locations, whose components variables may share, take the first slots in ascending order
    Vec<uint32_t> loc_slot;
    auto located = [](const Shader& sh, const Symbol& s) {
        return s.loc != kNone && (s.io_block == kNone || !sh.io_blocks[s.io_block].arr.arr() || vertex_qual(s.qual));
    };
    auto reserve = [&](const Shader& sh, uint32_t i) {
        const Symbol& s = sh.syms[i];
        if (!located(sh, s)) return;
        const uint32_t n = slots(sh, in_type(s));
        if (s.loc >= max || n > max - s.loc) return error("the location of '", sh.names.str(s.name), "' exceeds the varying limit");
        if (loc_slot.size() < s.loc + n) {
            uint32_t k = static_cast<uint32_t>(loc_slot.size());
            if (!loc_slot.resize(s.loc + n)) return error("out of memory");
            for (; k < loc_slot.size(); ++k) loc_slot[k] = kNone;
        }
        for (uint32_t k = 0; k < n; ++k) loc_slot[s.loc + k] = 0;
    };
    for (uint32_t i = 0; i < co.syms.size(); ++i)
        if (is_in(i)) reserve(co, i);
    for (uint32_t i = pr.prelude_syms; i < pr.syms.size(); ++i)
        if (is_out(i)) reserve(pr, i);
    if (!ok) return;
    for (uint32_t& l : loc_slot)
        if (l != kNone) l = next++;
    auto sized = [](const Shader& sh, const Symbol& s) {
        const int32_t n = s.type.dim(sized_dim(sh, s));
        return n > 0 ? static_cast<uint32_t>(n) : 0u;
    };
    // Slots of variable i of sh
    auto place = [&](const Shader& sh, uint32_t i, SymLink& l, const Type& t) {
        const Symbol& s = sh.syms[i];
        if (located(sh, s)) l.slot = loc_slot[s.loc], l.comp = first_comp(s), l.packed = l.aligned = l.comp != 0;
        else l.slot = next, next += slots(sh, t);
    };
    for (uint32_t i = 0; i < co.syms.size(); ++i) {
        const Symbol& f = co.syms[i];
        if (!is_in(i)) continue;
        const char* nm = co.names.str(f.name);
        const uint32_t v = match_out(pr, co, i);
        if (open_b) {
            const Type t = in_type(f);
            place(co, i, links[b][i], t);
            links[b][i].size = sized(co, f);
            expose(p.io_in, co, i, links[b][i], slots(co, t));
            continue;
        }
        if (v == kNone && (pr.flags & kShFixedFunction)) continue; // undefined with fixed-function vertex processing
        auto complain = [&](const char* what) {
            Str m;
            m << what << stage_name(a) << " shader";
            Str h;
            h << stage_name(b) << " shader varying '";
            error(h.c_str(), nm, m.c_str());
        };
        if (v == kNone) {
            complain("' is not declared in the ");
            continue;
        }
        const Type t = in_type(f);
        if (!same_struct_types(pr, in_type(pr.syms[v]), co, t, f.loc != kNone)) continue; // reported by match_stages()
        // GLSL 1.20 section 4.3.6: varyings the fragment shader reads must be written; GLSL 1.30 drops the rule (as Mesa)
        if (b == 1 && !pr.es && pr.version <= 120 && co.version <= 120 && !(pr.syms[v].flags & kSymWritten))
            complain("' is not written by the ");
        const bool inv = (pr.syms[v].flags & kSymInvariant) || (pr.flags & kShInvariantAll);
        // Invariance has to match until GLSL 4.20 and in GLSL ES 1.00 (as Mesa)
        const uint32_t ver = pr.version > co.version ? pr.version : co.version;
        if (!pr.es3 && (pr.es || (ver >= 120 && ver < 420)) && inv != ((f.flags & kSymInvariant) != 0))
            error("varying '", nm, "' has mismatched invariant qualifiers");
        if ((pr.syms[v].flags ^ f.flags) & kSymInterp) error("varying '", nm, "' has mismatched interpolation qualifiers");
        if ((pr.syms[v].flags ^ f.flags) & kSymSample) error("varying '", nm, "' has mismatched sample qualifiers");
        if (pr.syms[v].stream) error("varying '", nm, "' belongs to a vertex stream that is not rasterized");
        place(co, i, links[b][i], t);
        links[b][i].size = sized(co, f);
        links[a][v] = links[b][i];
    }
    // Outputs transform feedback records or another program may read
    for (uint32_t i = pr.prelude_syms; i < pr.syms.size(); ++i) {
        if (!is_out(i)) continue;
        SymLink& v = links[a][i];
        Type t = in_type(pr.syms[i]);
        const uint32_t sd = sized_dim(pr, pr.syms[i]) - vertex_qual(from);
        if (t.dim(sd) < 0 && v.size) t = t.with_dim(sd, static_cast<int32_t>(v.size));
        if (v.slot == kNone) place(pr, i, v, t);
        if (open) expose(p.io_out, pr, i, v, slots(pr, t));
    }
    uint32_t tc = 0;
    for (uint32_t s : stages())
        for (uint32_t i = 0; i < st(s).prelude_syms; ++i)
            if ((s == a || s == b) && !patch && st(s).syms[i].bi == Bi::kTexCoord && links[s][i].size > tc) tc = links[s][i].size;
    if (next + tc > max && !open && !open_b) next = vertex_arrays(co.stage) && co.stage != Stage::kGeometry ? pack_components(a, b, from, to) : pack_varyings(a, b, user);
    if (next > p.varying_vec4s && !patch) p.varying_vec4s = next;
    if (next + tc > max) error(patch ? "too many varyings of the patch" : "too many varyings");
}

// The next stage reads gl_ClipDistance and gl_CullDistance from generic varyings, four elements each
void Linker::distances(Bi bi, uint32_t a, uint32_t b, uint32_t& next) {
    const Shader &pr = st(a), &co = st(b);
    const uint32_t v = find_bi(pr, bi, out_qual(pr.stage)), f = find_bi(co, bi, in_qual(co.stage));
    auto size = [&](uint32_t s, uint32_t i) {
        return links[s][i].size ? links[s][i].size : static_cast<uint32_t>(st(s).syms[i].type.array);
    };
    const bool read = f != kNone && (use[b][f].flags & kSymUsed), control = a == kLinkControl, open = open_out(a, b) || (control && !read);
    if (read && open_in(a)) {
        links[b][f].slot = next, next += (size(b, f) + 3) / 4;
        expose(p.io_in, co, f, links[b][f], (size(b, f) + 3) / 4);
    }
    if (v == kNone || !(use[a][v].flags & (control ? kSymUsed : kSymWritten))) return;
    uint32_t n = size(a, v);
    if (open) {
        links[a][v].slot = next, next += (n + 3) / 4;
        if (open_out(a, b)) expose(p.io_out, pr, v, links[a][v], (n + 3) / 4);
    } else if (read) {
        const uint32_t m = size(b, f);
        if (m > n) {
            if (pr.syms[v].type.array > 0) error_pair(bi == Bi::kClipDistance ? "gl_ClipDistance is larger" : "gl_CullDistance is larger", "", " in the second of the ", a, b);
            links[a][v].size = n = m;
        }
        links[a][v].slot = links[b][f].slot = next;
        next += (n + 3) / 4;
    }
    if (a != last() || control) return;
    if (bi == Bi::kCullDistance) return void(p.cull_distances = n);
    p.flags |= kPrgClipDistance;
    p.clip_distances = n;
}

// Arrays without a size have the one their highest index needs
void Linker::limit_distances(uint32_t s) {
    const Shader& sh = st(s);
    uint32_t n[2] = {}; // inputs, outputs
    for (uint32_t i = 0; i < sh.prelude_syms; ++i)
        if (is_distance(sh.syms[i].bi) && (use[s][i].flags & kSymUsed) && sh.syms[i].qual != Qual::kVertIn)
            n[sh.syms[i].qual == out_qual(sh.stage)] += links[s][i].size ? links[s][i].size : static_cast<uint32_t>(sh.syms[i].type.array);
    if (sh.opt.max_cull_distances && (n[0] > sh.opt.max_cull_distances || n[1] > sh.opt.max_cull_distances))
        error("clip and cull distances of the ", stage_name(s), " shader exceed gl_MaxCombinedClipAndCullDistances");
}

// Finds the output an API name selects, like Block[1].member, array[2] or array[2].field.element[3]
bool Linker::capture_path(const char* nm, CapSym& cs, bool& whole) {
    const Shader& sh = ls();
    auto number = [](const char*& c, uint32_t& n) { // [n]
        if (c[0] != '[' || c[1] < '0' || c[1] > '9') return false;
        for (n = 0, ++c; *c >= '0' && *c <= '9' && n < 100000000u; ++c) n = n * 10 + static_cast<uint32_t>(*c - '0');
        return *c == ']' ? ++c, true : false;
    };
    auto word = [](const char*& c, const char* w) {
        size_t n = 0;
        while (w[n] && c[n] == w[n]) ++n;
        if (w[n] || (c[n] && c[n] != '[' && c[n] != '.')) return false;
        return c += n, true;
    };
    for (uint32_t i = 0; i < sh.syms.size(); ++i) {
        const Symbol& s = sh.syms[i];
        if (s.qual == Qual::kVertIn || !(s.flags & (kSymGlobal | kSymBuiltin))) continue;
        const bool out = s.bi == Bi::kNone ? s.qual == Qual::kVarying
                                           : s.bi == Bi::kPosition || s.bi == Bi::kPointSize || s.bi == Bi::kClipVertex ||
                                             is_distance(s.bi) || s.bi == Bi::kFrontColor || s.bi == Bi::kBackColor ||
                                             s.bi == Bi::kFrontSecondaryColor || s.bi == Bi::kBackSecondaryColor ||
                                             s.bi == Bi::kTexCoord || s.bi == Bi::kFogFragCoord || s.bi == Bi::kPrimitiveId ||
                                             s.bi == Bi::kLayer || s.bi == Bi::kViewport;
        if (!out) continue;
        // Members of a block without an instance name are captured by their own name
        const IoBlock* b = s.io_block != kNone ? &sh.io_blocks[s.io_block] : nullptr;
        const char* c = nm;
        Type t = s.type;
        uint32_t slot = 0, comp = 0, n;
        cs = {};
        cs.sym = i;
        auto index = [&](uint32_t limit) {
            if (!t.arr() || !number(c, n) || n >= limit) return false;
            if (cs.elem == kNone && t == s.type) cs.elem = n;
            t = t.elem(), slot += n * slots(sh, t), comp += n * comps(sh, t);
            return true;
        };
        if (b && b->instance && b->arr.arr()) {
            if (!word(c, sh.names.str(b->name))) continue;
            const char* m = c;
            for (uint32_t k = 0; k < b->arr.dims(); ++k)
                if (*m == '[' && !number(m, n)) return false;
            if (*m != '.' || !word(++m, sh.names.str(s.io_name))) continue;
            for (uint32_t k = 0; k < b->arr.dims(); ++k)
                if (!index(t.length() > 0 ? static_cast<uint32_t>(t.length()) : 8u)) return false;
            c = m;
        } else if (!word(c, sh.names.str(b && !b->instance ? s.io_name : s.name))) {
            continue;
        }
        while (*c) {
            if (*c == '[') {
                const uint32_t limit = t.length() > 0 ? static_cast<uint32_t>(t.length())
                                       : s.bi == Bi::kTexCoord ? vs.opt.max_texture_coords : 8u;
                if (!index(limit)) return false;
                continue;
            }
            if (*c++ != '.' || t.arr() || t.base != Base::kStruct) return false;
            const Struct& sd = sh.structs[t.strct];
            uint32_t k = 0;
            for (; k < sd.count && !word(c, sh.names.str(sh.members[sd.first + k].name)); ++k)
                slot += slots(sh, sh.members[sd.first + k].type), comp += comps(sh, sh.members[sd.first + k].type);
            if (k == sd.count) return false;
            t = sh.members[sd.first + k].type;
        }
        cs.type = t, cs.slot = slot, cs.comp = comp;
        whole = t.base == Base::kStruct;
        return true;
    }
    cs.sym = kNone;
    return false;
}

// The variables without members in cs follow each other from byte off on
void Linker::capture_leaves(const CapSym& cs, Str& name, uint32_t& off) {
    const Shader& sh = ls();
    const Type e = cs.type.elem();
    if (e.base != Base::kStruct && !e.arr()) {
        CapSym l = cs;
        l.name = add_str(name.c_str()), l.offset = off, off += comps(sh, cs.type) * 4;
        size_t at = caps.size(); // in the order of the buffers
        for (; at && (caps[at - 1].buffer > l.buffer || (caps[at - 1].buffer == l.buffer && caps[at - 1].offset > l.offset)); --at) {}
        if (!caps.push(l)) return error("out of memory");
        for (size_t k = caps.size() - 1; k > at; --k) caps[k] = caps[k - 1];
        caps[at] = l;
        return;
    }
    const Struct sd = e.arr() ? Struct{} : sh.structs[e.strct];
    const size_t mark = name.v.size();
    for (uint32_t i = 0; i < (cs.type.arr() ? static_cast<uint32_t>(cs.type.length()) : 1u); ++i) {
        if (cs.type.arr()) name << '[' << i << ']';
        const size_t m2 = name.v.size();
        CapSym m = cs;
        m.slot += i * slots(sh, e), m.comp += i * comps(sh, e);
        if (cs.type.arr() && cs.elem == kNone) m.elem = i;
        if (e.arr()) m.type = e, capture_leaves(m, name, off);
        for (uint32_t k = 0; k < (e.arr() ? 0u : sd.count); ++k) {
            m.type = sh.members[sd.first + k].type;
            name << '.' << sh.names.str(sh.members[sd.first + k].name);
            capture_leaves(m, name, off);
            name.v.resize(m2);
            m.slot += slots(sh, m.type), m.comp += comps(sh, m.type);
        }
        name.v.resize(mark);
    }
}

// Outputs with layout(xfb_offset), recorded instead of the varyings the API names (GL_ARB_enhanced_layouts)
void Linker::capture_layouts() {
    const Shader& sh = ls();
    for (uint32_t i = 0; i < sh.syms.size() && ok; ++i) {
        const Symbol& s = sh.syms[i];
        if (s.xfb_offset == kNone || s.qual != Qual::kVarying || !(s.flags & (kSymGlobal | kSymBuiltin)) || s.hidden) continue;
        const IoBlock* b = s.io_block != kNone ? &sh.io_blocks[s.io_block] : nullptr;
        uint32_t span = 0, n = 1; // bytes of one block of an array
        CapSym cs;
        cs.sym = i, cs.type = s.type, cs.buffer = s.xfb_buffer;
        if (b && b->arr.arr()) {
            uint32_t lo = kNone, hi = 0;
            cs.type = member_type(*b, s.type), n = b->arr.count();
            for (uint32_t k = b->first; k < b->first + b->count; ++k) {
                const uint32_t at = sh.syms[k].xfb_offset;
                if (at == kNone) continue;
                const uint32_t end = at + comps(sh, member_type(*b, sh.syms[k].type)) * 4;
                lo = at < lo ? at : lo, hi = end > hi ? end : hi;
            }
            span = hi - lo;
        }
        for (uint32_t k = 0; k < n; ++k) {
            Str name;
            if (b && b->arr.arr()) block_name(sh, *b, k, name), name << '.' << sh.names.str(s.io_name), cs.elem = k;
            else name << sh.names.str(b && !b->instance ? s.io_name : s.name);
            uint32_t off = s.xfb_offset + k * span;
            capture_leaves(cs, name, off);
            cs.slot += slots(sh, cs.type), cs.comp += comps(sh, cs.type);
        }
        Use& u = use[last()][i];
        u.flags |= kSymUsed | (is_distance(s.bi) ? kSymWritten : 0);
        const int32_t len = s.type.dim(sized_dim(sh, s));
        if (len > 0 && u.max_index < len - 1) u.max_index = len - 1;
    }
}

// Captured varyings are outputs of the vertex shader whether the fragment shader reads them or not
void Linker::capture_symbols(const Capture& c) {
    const Shader& sh = ls();
    capture_layouts();
    if (!caps.empty()) return;
    if (c.count && ((sh.flags & kShFixedFunction) || sh.stage == Stage::kTessCtrl)) return error("transform feedback varyings need a vertex, evaluation or geometry shader");
    uint32_t buffer = 0;
    for (uint32_t k = 0; k < c.count; ++k) {
        const char* nm = c.names[k];
        CapSym cs;
        bool whole = false;
        if (!c.separate && capture_layout_name(nm, cs.elem)) {
            cs.name = add_str(nm), cs.buffer = buffer, buffer += !cs.elem;
            if (buffer >= kMaxCaptureBuffers) return error("transform feedback varyings use too many buffers");
            caps.push(cs);
            continue;
        }
        if (!capture_path(nm, cs, whole)) {
            error("transform feedback varying '", nm, cs.sym == kNone ? "' is not an output of the last vertex processing stage"
                                                                      : "' is not an element of an output array or structure");
            continue;
        }
        if (whole) {
            error("transform feedback varying '", nm, "' is a structure or an array of blocks");
            continue;
        }
        const uint32_t n = cs.type.unsized() ? ~0u - cs.comp : comps(sh, cs.type); // an unsized array is captured to its end
        for (const CapSym& o : caps) {
            const uint32_t m = o.type.unsized() ? ~0u - o.comp : comps(sh, o.type);
            if (o.sym == cs.sym && o.comp < cs.comp + n && cs.comp < o.comp + m) error("transform feedback varying '", nm, "' is captured twice");
        }
        Use& u = use[last()][cs.sym];
        u.flags |= kSymUsed | (is_distance(sh.syms[cs.sym].bi) ? kSymWritten : 0);
        if (cs.elem != kNone && static_cast<int32_t>(cs.elem) > u.max_index) u.max_index = static_cast<int32_t>(cs.elem);
        cs.name = add_str(nm), cs.buffer = c.separate ? k : buffer;
        caps.push(cs);
    }
}

// Places every captured component in its buffer once the outputs are laid out
void Linker::capture_decls(const Capture& c) {
    const bool placed = !caps.empty() && caps[0].offset != kNone;
    p.capture_separate = c.separate;
    uint32_t at[kMaxCaptureBuffers] = {}, stream[kMaxCaptureBuffers] = {kNone, kNone, kNone, kNone};
    if (!placed && c.separate && c.count > kMaxCaptureBuffers) return error("too many transform feedback varyings");
    const uint32_t max = placed ? ls().opt.max_xfb_components : c.max_comps;
    for (uint32_t k = 0; k < caps.size(); ++k) {
        const CapSym& cs = caps[k];
        if (cs.sym == kNone) {
            p.captured.push({cs.name, GlType::kNone, cs.elem, cs.buffer, at[cs.buffer]});
            if ((at[cs.buffer] += cs.elem * 4u) > max * 4u) return error("too many transform feedback components");
            p.capture_stride[cs.buffer] = static_cast<uint16_t>(at[cs.buffer]);
            continue;
        }
        const Symbol& s = ls().syms[cs.sym];
        const SymLink& l = links[last()][cs.sym];
        const Type e = cs.type.elem();
        const uint32_t size = s.bi == Bi::kClipDistance ? p.clip_distances : s.bi == Bi::kCullDistance ? p.cull_distances : l.size ? l.size : cs.type.count();
        const uint32_t n = !cs.type.arr() ? 1u : cs.type == s.type ? size : cs.type.count();
        const uint32_t b = cs.buffer, comps = n * e.cols * e.rows;
        if (stream[b] != kNone && stream[b] != s.stream) return error("transform feedback varying '", p.str(cs.name), "' belongs to another vertex stream than those before it in the buffer");
        stream[b] = s.stream;
        if (placed && cs.offset < at[b]) return error("transform feedback varying '", p.str(cs.name), "' overlaps another one in the buffer");
        if (placed) at[b] = cs.offset;
        if (at[b] / 4u + comps > max) return error("too many transform feedback components in '", p.str(cs.name), "'");
        const uint32_t stride = placed ? ls().xfb_stride[b] : kNone;
        if (stride != kNone && at[b] + comps * 4u > stride) return error("transform feedback varying '", p.str(cs.name), "' exceeds layout(xfb_stride)");
        p.captured.push({cs.name, gl_type(e), n, b, at[b]});
        uint8_t sidx = 0;
        const Sem sem = s.bi == Bi::kNone || s.bi == Bi::kClipVertex ? Sem::kGeneric
                        : s.bi == Bi::kClipDistance ? Sem::kClipDist
                        : s.bi == Bi::kCullDistance ? Sem::kCullDist
                        : s.bi == Bi::kLayer ? Sem::kLayer
                        : s.bi == Bi::kViewport ? Sem::kViewport
                        : s.bi == Bi::kPrimitiveId ? Sem::kPrimitiveId : out_sem(s.bi, sidx);
        const uint32_t base = sem == Sem::kGeneric ? l.slot : sidx;
        for (uint32_t v = 0; v < n * e.cols; ++v)
            for (uint32_t r = 0; r < e.rows; ++r, at[b] += 4u) {
                // Packed varyings, clip and cull distances are laid out by component
                const bool dense = (l.packed && !l.aligned) || sem == Sem::kClipDist || sem == Sem::kCullDist;
                const uint32_t comp = dense ? (l.packed ? base : 0u) + cs.comp + v * e.rows + r : (base + cs.slot + v) * 4u + l.comp + r;
                const uint8_t slot = static_cast<uint8_t>(comp / 4u), lane = static_cast<uint8_t>(comp & 3u);
                CaptureDecl* last = p.capture_decls.empty() ? nullptr : &p.capture_decls[p.capture_decls.size() - 1u];
                if (last && last->sem == sem && last->index == slot && last->buffer == b && last->first + last->count == lane) {
                    ++last->count;
                    continue;
                }
                p.capture_decls.push({sem, slot, lane, 1, static_cast<uint8_t>(b), static_cast<uint16_t>(at[b]), s.stream});
            }
        p.capture_stride[b] = static_cast<uint16_t>(stride != kNone ? stride : at[b]);
    }
}

// Both faces' colors must match the interpolation qualifier of the fragment shader's color
void Linker::color_qualifiers() {
    const Shader& pr = ls();
    constexpr const char* kIn[2] = {"gl_Color", "gl_SecondaryColor"};
    constexpr const char* kOut[2][2] = {{"gl_FrontColor", "gl_BackColor"}, {"gl_FrontSecondaryColor", "gl_BackSecondaryColor"}};
    for (int c = 0; c < 2; ++c) {
        const uint32_t f = find_sym(fs, kIn[c]);
        if (f == kNone || !(fs.syms[f].flags & kSymUsed)) continue;
        p.color_qualified[c] = fs.syms[f].flags & kSymInterp;
        if (pr.flags & kShFixedFunction) continue;
        for (const char* nm : kOut[c]) {
            const uint32_t v = find_sym(pr, nm);
            if (v != kNone && (pr.syms[v].flags & kSymWritten) && ((pr.syms[v].flags ^ fs.syms[f].flags) & kSymInterp))
                error("interpolation qualifiers of '", nm, "' and the fragment shader input differ");
        }
    }
}

// User-defined fragment outputs: layout(location, index), then glBindFragDataLocation(Indexed), then the lowest free
// locations of index 0
// (GL 3.0 section 3.9.2, GL_ARB_explicit_attrib_location)
void Linker::frag_outputs(const AttribBinding* binds, size_t nb) {
    const uint32_t max = fs.opt.max_draw_buffers < 32 ? fs.opt.max_draw_buffers : 32;
    uint32_t used[2] = {};
    uint8_t comps_used[2][32] = {};
    for (uint32_t pass = 0; pass < 3; ++pass)
        for (uint32_t i = 0; i < fs.syms.size(); ++i) {
            const Symbol& s = fs.syms[i];
            if (s.qual != Qual::kFragOut || s.bi != Bi::kNone || !(use[1][i].flags & kSymUsed)) continue;
            const char* nm = fs.names.str(s.name);
            uint32_t loc = s.loc, index = s.loc != kNone ? s.index : 0;
            for (size_t b = 0; s.loc == kNone && b < nb; ++b)
                if (binds[b].name && str_eq(binds[b].name, nm)) loc = binds[b].location, index = binds[b].index;
            if (pass != (s.loc != kNone ? 0u : loc != kNone ? 1u : 2u)) continue;
            const uint32_t limit = index ? fs.opt.max_dual_source_draw_buffers : max;
            if (!limit) {
                error("fragment shader output '", nm, "' uses index 1 without dual-source blending");
                continue;
            }
            const uint32_t n = !s.type.arr() ? 1 : links[1][i].size ? links[1][i].size : static_cast<uint32_t>(s.type.array);
            const uint64_t bits = n < 32 ? (uint64_t{1} << n) - 1 : 0xffffffffu;
            if (pass == 2)
                for (loc = 0; loc + n <= max && (used[0] & (bits << loc));) ++loc;
            if (loc >= limit || n > limit - loc) {
                error("fragment shader output '", nm, "' does not fit into the available draw buffers");
                continue;
            }
            const uint8_t mask = static_cast<uint8_t>(mask_n(s.type.rows) << first_comp(s));
            for (uint32_t k = 0; k < n; ++k) {
                uint8_t& at = comps_used[index][loc + k];
                if (at & mask) error("fragment shader output '", nm, "' overlaps the location of another output");
                else if (at && (p.int_outputs >> (loc + k) & 1) != s.type.integer()) error("fragment shader output '", nm, "' differs in type from another one of its location");
                at |= mask;
            }
            used[index] |= static_cast<uint32_t>(bits << loc);
            if (s.type.integer()) p.int_outputs |= static_cast<uint32_t>(bits << loc);
            links[1][i].slot = loc, links[1][i].index = static_cast<uint8_t>(index);
            links[1][i].comp = first_comp(s), links[1][i].packed = links[1][i].aligned = first_comp(s) != 0;
            p.frag_outputs.push({add_str(nm), gl_type(s.type.elem()), loc, n, s.type.arr(), static_cast<uint8_t>(index)});
        }
}

void Linker::io_leaves(Vec<Resource>& to, const Shader& sh, const Type& t, Str& name, Resource r) {
    const Type e = t.elem();
    const size_t mark = name.v.size();
    if (e.base != Base::kStruct && !e.arr()) {
        r.name = add_str(name.c_str()), r.type = gl_type(e);
        if (t.arr()) r.is_array = true, r.array = t.array > 0 ? static_cast<uint32_t>(t.array) : 1u, r.step *= slots(sh, e);
        to.push(r);
        return;
    }
    for (uint32_t i = 0; i < (t.arr() ? static_cast<uint32_t>(t.length()) : 1u); ++i) {
        if (t.arr()) name << '[' << i << ']';
        Resource m = r;
        if (r.location != kNoSlot) m.location += i * r.step * slots(sh, e);
        if (e.arr()) io_leaves(to, sh, e, name, m);
        const uint32_t members = e.arr() ? 0 : sh.structs[e.strct].count;
        for (uint32_t k = 0; k < members; ++k) {
            const Member& mb = sh.members[sh.structs[e.strct].first + k];
            const size_t m2 = name.v.size();
            name << '.' << sh.names.str(mb.name);
            m.step = 1;
            io_leaves(to, sh, mb.type, name, m);
            if (m.location != kNoSlot) m.location += slots(sh, mb.type);
            name.v.resize(m2);
        }
        name.v.resize(mark);
    }
}

// Lists the active inputs or outputs of a stage for GL_ARB_program_interface_query
void Linker::io_resources(uint32_t s, bool out) {
    const Shader& sh = st(s);
    const Qual q = out ? out_qual(sh.stage) : in_qual(sh.stage), pq = out ? Qual::kPatchOut : Qual::kPatchIn;
    for (uint32_t i = 0; i < sh.syms.size(); ++i) {
        const Symbol& y = sh.syms[i];
        const bool builtin = y.bi > Bi::kState && y.bi != Bi::kGroupSize, api = out ? s == 1 : !s; // locations are assigned for the application
        if (builtin ? out == ((y.flags & kSymReadOnly) != 0) : (y.qual != q && y.qual != pq) || !(y.flags & kSymGlobal)) continue;
        if (!(use[s][i].flags & (out && (s != 1 || builtin) ? kSymWritten : kSymUsed))) continue;
        Type t = y.type;
        const uint32_t sd = sized_dim(sh, y);
        if (links[s][i].size && (t.dim(sd) < 0 || y.bi == Bi::kFragData)) t = t.with_dim(sd, static_cast<int32_t>(links[s][i].size));
        Resource r;
        r.stages = static_cast<uint8_t>(1u << s), r.builtin = builtin, r.step = vertex_qual(y.qual) ? 0 : 1, r.patch = patch_qual(y.qual);
        if (!builtin) {
            r.location = api ? links[s][i].slot : y.loc;
            r.component = first_comp(y), r.index = links[s][i].index;
        }
        Str name;
        const IoBlock* b = y.io_block != kNone ? &sh.io_blocks[y.io_block] : nullptr;
        if (b && vertex_qual(y.qual)) t = t.elem(), r.step = 1; // the block name stands for every vertex
        if (b && b->instance && b->arr.arr() && !vertex_qual(y.qual)) {
            t = member_type(*b, t);
            for (uint32_t k = 0; k < b->arr.count(); ++k, name.v.resize(0)) {
                block_name(sh, *b, k, name);
                name << '.' << sh.names.str(y.io_name);
                io_leaves(out ? p.outputs : p.inputs, sh, t, name, r);
            }
            continue;
        }
        name << sh.names.str(b && !b->instance ? y.io_name : y.name);
        io_leaves(out ? p.outputs : p.inputs, sh, t, name, r);
    }
}

void Linker::io_sizes(uint32_t s) {
    const Shader& sh = st(s);
    for (uint32_t i = 0; i < sh.syms.size(); ++i) {
        const Symbol& sy = sh.syms[i];
        if (!sy.type.arr() || !(use[s][i].flags & kSymUsed)) continue;
        const uint32_t sd = sized_dim(sh, sy);
        if (sy.bi == Bi::kTexCoord) links[s][i].size = active_size(sy.type, use[s][i], sh.opt.max_texture_coords, sd);
        else if (sy.bi == Bi::kFragData) links[s][i].size = active_size(sy.type, use[s][i], sh.opt.max_draw_buffers, sd);
        else if (sy.type.dim(sd) < 0 && sy.qual != Qual::kUniform && sy.qual != Qual::kBuffer) links[s][i].size = active_size(sy.type, use[s][i], 1, sd);
    }
}

void Linker::attributes(const AttribBinding* binds, size_t nb) {
    uint32_t used = 0;
    struct Pending {
        uint32_t sym, locs;
    };
    Vec<Pending> autos;
    auto take = [&](uint32_t sym, uint32_t loc, uint32_t locs) {
        const char* nm = vs.names.str(vs.syms[sym].name);
        if (loc >= kMaxAttribLocs || locs > kMaxAttribLocs - loc || loc + locs > vs.opt.max_vertex_attribs) {
            error("attribute '", nm, "' location out of range");
            return;
        }
        // Aliased locations are allowed (GL 2.1 section 2.15.3), but in GLSL ES 3; automatic locations avoid every taken one
        const uint32_t bits = ((1u << locs) - 1) << loc;
        if (vs.es3 && (used & bits)) return error("attribute '", nm, "' shares its location with another one");
        used |= bits;
        links[0][sym].slot = loc;
        links[0][sym].comp = first_comp(vs.syms[sym]), links[0][sym].packed = links[0][sym].aligned = links[0][sym].comp != 0;
        Attribute a;
        a.name = add_str(nm), a.type = gl_type(vs.syms[sym].type.base_elem()), a.array = static_cast<uint8_t>(vs.syms[sym].type.count()), a.location = static_cast<uint8_t>(loc);
        a.locs = static_cast<uint8_t>(locs), a.builtin = vs.syms[sym].bi == Bi::kAttrib;
        a.is_array = vs.syms[sym].type.arr();
        p.attribs.push(a);
    };
    for (uint32_t i = 0; i < vs.syms.size(); ++i) {
        const Symbol& s = vs.syms[i];
        if (!(use[0][i].flags & kSymUsed)) continue;
        if (s.bi == Bi::kAttrib) take(i, s.loc, 1);
        if (s.bi != Bi::kVertexId && s.bi != Bi::kInstanceId && s.bi != Bi::kDrawParam) continue;
        Attribute a; // active without a location (GL 3.2 section 2.11.3)
        a.name = add_str(vs.names.str(s.name)), a.type = gl_type(s.type), a.locs = 0, a.builtin = true;
        p.attribs.push(a);
    }
    // layout(location) takes precedence over glBindAttribLocation (ARB_explicit_attrib_location, section 2.11.3)
    for (uint32_t i = 0; i < vs.syms.size(); ++i) {
        const Symbol& s = vs.syms[i];
        if (s.qual == Qual::kAttribute && s.bi != Bi::kAttrib && s.loc != kNone && (use[0][i].flags & kSymUsed))
            take(i, s.loc, slots(vs, s.type));
    }
    for (uint32_t i = 0; i < vs.syms.size(); ++i) {
        const Symbol& s = vs.syms[i];
        if (s.qual != Qual::kAttribute || s.bi == Bi::kAttrib || s.loc != kNone || !(use[0][i].flags & kSymUsed)) continue;
        const char* nm = vs.names.str(s.name);
        uint32_t loc = kNone;
        for (size_t b = 0; b < nb; ++b)
            if (binds[b].name && str_eq(binds[b].name, nm)) loc = binds[b].location;
        if (loc != kNone) take(i, loc, slots(vs, s.type));
        else autos.push({i, slots(vs, s.type)});
    }
    for (const Pending& a : autos) {
        if (a.locs > kMaxAttribLocs) return error("too many vertex attributes");
        uint32_t loc = 0;
        const uint32_t bits = (1u << a.locs) - 1;
        while (loc + a.locs <= kMaxAttribLocs && (used & (bits << loc))) ++loc;
        if (loc + a.locs > kMaxAttribLocs) {
            error("too many vertex attributes");
            return;
        }
        take(a.sym, loc, a.locs);
    }
}

bool Linker::lower(uint32_t s, Module& m) {
    Vec<uint8_t> targets;
    for (const SamplerUnit& u : p.samplers) targets.push(static_cast<uint8_t>(u.target));
    LowerIn in{&st(s), links[s].data(), p.uniform_vec4s[s], targets.data(), static_cast<uint32_t>(targets.size()), &p.log, p.sampler_lod[s],
               next(s) != kNone && next(s) != kLinkFragment ? &p.stage(next(s)).inputs : nullptr, p.sbuf_size[s], p.image_size[s], p.tex_samples[s], 0, {}};
    if (!lower_shader(in, m)) return false;
    // precise and invariant results may not be contracted or reassociated: their shaders keep every float op apart
    bool exact = (st(s).flags & (kShPrecise | kShInvariantAll)) != 0;
    for (const Symbol& y : st(s).syms) exact |= (y.flags & kSymInvariant) != 0;
    if (exact)
        for (Inst& i : m.code) i.exact = true;
    // Constant array data follows the stage's uniforms and size slots in its constant buffer
    if (!in.const_data.empty()) {
        const size_t at = p.defaults[s].size();
        if (!p.defaults[s].resize(at + in.const_data.size())) return false;
        for (size_t k = 0; k < in.const_data.size(); ++k) p.defaults[s][at + k] = in.const_data[k];
        p.uniform_vec4s[s] += static_cast<uint32_t>(in.const_data.size() / 4);
    }
    const uint8_t bit = static_cast<uint8_t>(1u << s);
    for (const StorageBuf& b : m.sbufs) {
        if (!b.writes) continue;
        for (StorageBlock& x : p.storage)
            if ((x.stages & bit) && x.slot[s] == b.binding) x.writes |= bit;
        for (StorageBlock& x : p.counters)
            if ((x.stages & bit) && x.slot[s] == b.binding) x.writes |= bit;
    }
    for (const Image& i : m.images)
        for (ImageUnit& x : p.images)
            if (i.writes && (x.stages & bit) && x.unit[s] == i.unit) x.writes |= bit;
    for (uint32_t i = 0; i < p.samplers.size(); ++i) p.samplers[i].scalar |= in.scalar_shadow >> i & 1u;
    optimize(m);
    if (m.outputs.size() > (s == kLinkControl ? kMaxPatchIo : kMaxIo) || m.inputs.size() > (s == kLinkEval ? kMaxPatchIo : kMaxIo)) {
        error(stage_name(s), " shader exceeds the limit of input or output slots");
        return false;
    }
    const char* err = nullptr;
    if (!validate(m, &err)) {
        error("internal error: generated IR does not validate: ", err ? err : "?");
        return false;
    }
    return true;
}

// Uniforms, blocks, atomic counters and images of all stages
bool Linker::shared_resources() {
    gather_uniforms();
    blocks(false);
    blocks(true);
    if (ok) counters();
    if (ok) reserve_locations();
    if (!ok) return false;
    layout_uniforms();
    if (!ok) return false;
    list_active();
    for (uint32_t s : stages())
        if (ok) subroutines(s);
    if (!ok) return false;
    assign_locations();
    return ok;
}

bool Linker::run_compute() {
    if (!vs.ok || vs.stage != Stage::kCompute) return error("cannot link shaders that failed to compile"), false;
    if (vs.main == kNone || vs.fns[vs.main].body == kNone) return error("compute shader has no main() function"), false;
    if (!vs.local_size[0]) return error("compute shader declares no local size"), false;
    collect_uses(vs, use[0], fused[0]);
    keep_initialized(0);
    links[0].resize(vs.syms.size());
    if (!shared_resources()) return false;
    io_sizes(0);
    io_resources(0, false);
    if (!lower(0, p.vs)) return false;
    if (p.vs.shared_bytes > vs.opt.max_shared_bytes) error("shared variables exceed GL_MAX_COMPUTE_SHARED_MEMORY_SIZE");
    return ok && !p.strings.failed() && !p.uniforms.failed() && !p.locations.failed() && !p.inputs.failed() && !p.buffer_vars.failed();
}

bool Linker::run(const AttribBinding* binds, size_t nb, const AttribBinding* frag, size_t nf, const Capture& cap) {
    constexpr Stage kKinds[kLinkStages] = {Stage::kVertex, Stage::kFragment, Stage::kGeometry, Stage::kTessCtrl, Stage::kTessEval};
    for (uint32_t s : stages()) {
        if (!st(s).ok) return error("cannot link shaders that failed to compile"), false;
        if (st(s).stage != kKinds[s]) return error("link requires one vertex and one fragment shader"), false;
    }
    auto es_version = [](const Shader& s) { return s.es ? 100u : uint32_t{s.es3}; };
    uint32_t es = kNone;
    for (uint32_t s : stages()) { // those standing in for missing stages take any
        if (st(s).flags & kShFixedFunction) continue;
        if (es != kNone && es_version(st(s)) != es) {
            error(es && es_version(st(s)) ? "cannot link shaders of different GLSL ES versions" : "cannot link GLSL ES and desktop GLSL shaders");
            return false;
        }
        es = es_version(st(s));
    }
    for (uint32_t s : stages()) {
        if (st(s).main == kNone || st(s).fns[st(s).main].body == kNone) {
            error(stage_name(s), " shader has no main() function");
            return false;
        }
        collect_uses(st(s), use[s], fused[s]);
        keep_initialized(s);
        links[s].resize(st(s).syms.size());
    }
    if (last() != kLinkVertex && (vs.flags & kShFixedFunction) && !separable) error("a geometry or tessellation shader needs a vertex shader");
    const Shader *gs = shs[kLinkGeometry], *tc = shs[kLinkControl], *te = shs[kLinkEval];
    if (tc && !te && !separable) error("a tessellation control shader needs an evaluation shader");
    if (tc && tc->patch_vertices == kNoSlot) error("tessellation control shader declares no layout(vertices)");
    if (te && !(te->tess_set & kTessDomain)) error("tessellation evaluation shader declares no primitive mode");
    if (gs) {
        if (!gs->gs_has_in || !gs->gs_has_out || gs->gs_max_vertices == kNoSlot)
            error("geometry shader declares no ", !gs->gs_has_in ? "input primitive" : !gs->gs_has_out ? "output primitive" : "max_vertices");
        if (gs->flags & kShBadStream) error("geometry shader emits to a vertex stream beyond GL_MAX_VERTEX_STREAMS");
        if ((gs->flags & kShStreams) && gs->gs_out != GsPrim::kPoints) error("a geometry shader with several vertex streams must output points");
    }
    capture_symbols(cap);
    if (!ok) return false;
    // gl_ClipVertex needs all clip planes
    constexpr const char* kDistances[] = {"gl_ClipDistance", "gl_CullDistance"};
    const uint32_t cv = find_sym(ls(), "gl_ClipVertex");
    if (cv != kNone && (use[last()][cv].flags & kSymWritten)) {
        p.flags |= kPrgClipVertex;
        for (const char* nm : kDistances) {
            const uint32_t cd = find_sym(ls(), nm);
            if (cd == kNone || !(use[last()][cd].flags & kSymWritten)) continue;
            error("gl_ClipVertex and ", nm, " cannot both be written");
            return false;
        }
        const uint32_t cp = find_sym(ls(), "gl_ClipPlane");
        if (cp != kNone) use[last()][cp].flags |= kSymUsed | kSymDynIndex;
    }
    const uint32_t ps = find_sym(ls(), "gl_PointSize");
    if (ps != kNone && (use[last()][ps].flags & kSymWritten)) p.flags |= kPrgPointSize;
    const uint32_t vid = find_sym(vs, "gl_VertexID");
    if (vid != kNone && (use[0][vid].flags & kSymUsed)) p.flags |= kPrgVertexId;
    const uint32_t pid = find_sym(fs, "gl_PrimitiveID");
    if (pid != kNone && (use[1][pid].flags & kSymUsed)) p.flags |= kPrgPrimitiveId;
    if (fs.flags & kShDiscard) p.flags |= kPrgDiscard;
    if (fs.flags & kShFragDepth) p.flags |= kPrgFragDepth;
    if (fs.flags & kShUpperLeft) p.flags |= kPrgUpperLeft;
    if (fs.flags & kShFragData) p.flags |= kPrgFragData;
    check_globals();
    if (!shared_resources()) return false;
    for (uint32_t s : stages()) io_sizes(s), limit_distances(s);
    if (!ok) return false;
    varyings();
    capture_decls(cap);
    attributes(binds, nb);
    frag_outputs(frag, nf);
    if (!p.images.empty() || !p.storage.empty()) {
        uint32_t n = 0;
        for (const FragOutput& o : p.frag_outputs) n += o.array;
        for (const ImageUnit& i : p.images) n += static_cast<uint32_t>(__builtin_popcount(i.stages));
        for (const StorageBlock& b : p.storage) n += static_cast<uint32_t>(__builtin_popcount(b.stages));
        if (n > vs.opt.max_shader_outputs) error("too many images, shader storage blocks and fragment shader outputs together");
    }
    if (!ok) return false;
    io_resources(!(vs.flags & kShFixedFunction) ? kLinkVertex : next(kLinkVertex), false);
    io_resources(!(fs.flags & kShFixedFunction) ? kLinkFragment : last(), true);
    for (uint32_t k = kLinkStages; k-- > 0;) // a stage writes what the one after it reads
        if (const uint32_t s = kPipeOrder[k]; p.has(s) && !lower(s, p.stage(s))) return ok = false;
    if (tc) control_size();
    uint32_t comps = 0;
    for (const Io& o : p.gs.outputs) comps += static_cast<uint32_t>(__builtin_popcount(o.mask));
    if (gs && comps * gs->gs_max_vertices > gs->opt.max_geometry_components) error("geometry shader exceeds gl_MaxGeometryTotalOutputComponents");
    for (const Io& o : p.fs.outputs)
        if (o.sem == Sem::kColor) p.color_outputs |= 1u << o.index;
    return ok && !p.strings.failed() && !p.uniforms.failed() && !p.locations.failed() && !p.attribs.failed() && !p.frag_outputs.failed() &&
           !p.captured.failed() && !p.capture_decls.failed() && !p.io_in.failed() && !p.io_out.failed() && !p.inputs.failed() &&
           !p.outputs.failed() && !p.buffer_vars.failed();
}

} // namespace

// Only the last member of a storage block is sized at run time; indices of the others are constant
static bool arrays_sized(const Shader* s, Program& out) {
    if (!s || !(s->flags & kShNoSize)) return true;
    log_str(out.log, "error: only the last member of a storage block may be an array without a size\n");
    return false;
}

bool link_compute(const Shader& cs, Program& out, bool separable) {
    return fill(out, [&](Program& made) {
        made.compute = true, made.separable = separable;
        bool ok = arrays_sized(&cs, made);
        if (ok) {
            Linker l(cs, cs, nullptr, nullptr, nullptr, made, separable);
            ok = l.run_compute();
        }
        if (made.strings.empty()) made.strings.push(0);
        log_str(made.log, "");
        return ok;
    });
}

bool link(const Shader& vs, const Shader& fs, const AttribBinding* binds, size_t nbinds, Program& out,
          const AttribBinding* frag, size_t nfrag, const Capture& capture, const Shader* gs, bool separable, const Shader* tc, const Shader* te) {
    return fill(out, [&](Program& made) {
        made.has_gs = gs != nullptr, made.has_tc = tc != nullptr, made.has_te = te != nullptr, made.separable = separable;
        bool ok = arrays_sized(&vs, made) && arrays_sized(&fs, made) && arrays_sized(gs, made) && arrays_sized(tc, made) && arrays_sized(te, made);
        if (ok) {
            Linker l(vs, fs, gs, tc, te, made, separable);
            ok = l.run(binds, nbinds, frag, nfrag, capture);
        }
        if (made.strings.empty()) made.strings.push(0);
        log_str(made.log, "");
        return ok;
    });
}

namespace {

// Splits "name[idx]"; false without a valid subscript
bool subscript(const char* name, size_t len, size_t& base, uint32_t& idx) {
    if (!len || name[len - 1] != ']') return false;
    size_t lb = len - 1;
    while (lb > 0 && name[lb] != '[') --lb;
    if (name[lb] != '[' || lb + 2 > len - 1) return false;
    if (name[lb + 1] == '0' && lb + 2 < len - 1) return false; // no leading zeros (GL 4.3 section 7.3.1)
    idx = 0;
    for (size_t k = lb + 1; k < len - 1; ++k) {
        if (name[k] < '0' || name[k] > '9' || idx > 100000000u) return false;
        idx = idx * 10 + static_cast<uint32_t>(name[k] - '0');
    }
    base = lb;
    return true;
}

} // namespace

bool find_uniform(const Program& p, const char* name, size_t len, uint32_t& uniform, uint32_t& element) {
    for (uint32_t i = 0; i < p.uniforms.size(); ++i)
        if (str_eqn(name, len, p.str(p.uniforms[i].name))) {
            uniform = i, element = 0;
            return true;
        }
    size_t lb;
    uint32_t idx;
    if (!subscript(name, len, lb, idx)) return false;
    for (uint32_t i = 0; i < p.uniforms.size(); ++i) {
        const Uniform& u = p.uniforms[i];
        if (u.is_array && idx < u.array && str_eqn(name, lb, p.str(u.name))) {
            uniform = i, element = idx;
            return true;
        }
    }
    return false;
}

bool find_resource(const Program& p, const Vec<Resource>& list, const char* name, size_t len, uint32_t& resource, uint32_t& element) {
    size_t lb = len;
    uint32_t idx = 0;
    const bool sub = subscript(name, len, lb, idx);
    for (uint32_t i = 0; i < list.size(); ++i) {
        const Resource& r = list[i];
        const bool whole = str_eqn(name, len, p.str(r.name));
        if (!whole && !(sub && r.is_array && idx < r.array && str_eqn(name, lb, p.str(r.name)))) continue;
        resource = i, element = whole ? 0 : idx;
        return true;
    }
    return false;
}

bool find_sub_uniform(const Program& p, uint32_t stage, const char* name, size_t len, uint32_t& uniform, uint32_t& element) {
    size_t lb = len;
    uint32_t idx = 0;
    const bool sub = subscript(name, len, lb, idx);
    for (uint32_t i = 0; i < p.sub_uniforms.size(); ++i) {
        const SubUniform& u = p.sub_uniforms[i];
        const bool whole = str_eqn(name, len, p.str(u.name));
        if (u.stage != stage || (!whole && !(sub && u.is_array && idx < u.array && str_eqn(name, lb, p.str(u.name))))) continue;
        return uniform = i, element = whole ? 0 : idx, true;
    }
    return false;
}

uint32_t sub_locations(const Program& p, uint32_t stage) {
    uint32_t n = 0;
    for (const SubUniform& u : p.sub_uniforms)
        if (u.stage == stage && u.location + u.array > n) n = u.location + u.array;
    return n;
}

uint32_t sub_indices(const Program& p, uint32_t stage) {
    uint32_t n = 0;
    for (const Subroutine& f : p.subroutines)
        if (f.stage == stage && f.index >= n) n = f.index + 1;
    return n;
}

int32_t find_attrib(const Program& p, const char* name, size_t len) {
    size_t lb = len;
    uint32_t idx = 0;
    const bool sub = subscript(name, len, lb, idx);
    for (const Attribute& a : p.attribs)
        if (str_eqn(name, lb, p.str(a.name)) && (!sub || (a.is_array && idx < a.array)))
            return static_cast<int32_t>(a.location + idx * (a.locs / a.array));
    return -1;
}

bool capture_layout_name(const char* name, uint32_t& skip) {
    skip = 0;
    if (str_eq(name, "gl_NextBuffer")) return true;
    if (!starts_with(name, "gl_SkipComponents")) return false;
    const char* n = name + 17;
    if (n[0] < '1' || n[0] > '4' || n[1]) return false;
    return skip = static_cast<uint32_t>(n[0] - '0'), true;
}

int32_t find_frag_output(const Program& p, const char* name, size_t len, uint32_t* index) {
    size_t lb = len;
    uint32_t idx = 0;
    const bool sub = subscript(name, len, lb, idx);
    for (const FragOutput& o : p.frag_outputs)
        if (str_eqn(name, sub ? lb : len, p.str(o.name)) && (!sub || (o.is_array && idx < o.array))) {
            if (index) *index = o.index;
            return static_cast<int32_t>(o.location + idx);
        }
    return -1;
}

} // namespace gpu::shader::glsl
