// GLSL parser and semantic analysis: declarations, statements, expression typing, overload resolution
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/glsl/internal.h"

namespace gpu::shader::glsl {
namespace {

enum EntKind : uint8_t { kEntVar, kEntStruct, kEntFn, kEntBlock, kEntIoBlock, kEntSubType };

constexpr uint32_t kIoName = 0x80000000u; // Ent::id of a kEntBlock naming an input or output block

struct Ent {
    uint32_t name;
    EntKind kind;
    uint32_t id;
};

struct Quals {
    Qual q = Qual::kNone;
    bool invariant = false, centroid = false, konst = false;
    uint8_t prec = 0;                    // kPrec*
    bool io = false;                     // declared with in / out instead of attribute / varying
    uint16_t interp = 0;                 // kSymFlat, kSymNoPersp or kSymSmooth
    uint32_t loc = kNone, index = kNone; // layout(location = N, index = M)
    Packing packing = Packing::kNone;    // layout(std140 / shared / packed)
    uint8_t major = 0;                   // layout(column_major: 1, row_major: 2)
    uint8_t coord = 0;                   // layout(origin_upper_left: 1, pixel_center_integer: 2)
    uint8_t prims = 0;                   // geometry shader primitive: bit in kGsLayouts
    uint32_t max_vertices = kNone;       // layout(max_vertices = N)
    uint32_t vertices = kNone;           // layout(vertices = N) of a control shader
    uint16_t tess = 0;                   // evaluation shader layouts: bits in kTessLayouts
    bool patch = false, sample = false, precise = false;
    uint32_t invocations = kNone, stream = kNone; // layout(invocations = N) in, layout(stream = N) out
    uint8_t depth = 0;                   // layout(depth_any: 1, depth_greater: 2, depth_less: 3, depth_unchanged: 4)
    uint32_t binding = kNone, component = kNone, offset = kNone, align = kNone;
    uint32_t xfb_buffer = kNone, xfb_offset = kNone, xfb_stride = kNone;
    uint32_t size_x = kNone, size_y = kNone, size_z = kNone; // layout(local_size_x = N, ...)
    uint8_t mem = 0;                     // kMem*
    uint8_t format = 0;                  // image format: index into kImageFormats + 1
    bool early = false;                  // layout(early_fragment_tests)
    bool sub = false;                    // 'subroutine', for a function with nsub types at sub_types in Shader::lists
    uint32_t sub_types = 0, nsub = 0;
    uint32_t sub_type = kNone;           // type of a subroutine uniform, a Function
    bool layout = false;                 // has a layout qualifier, the first at token at
    Token at{};
    uint16_t aux() const { return static_cast<uint16_t>((centroid ? kSymCentroid : 0) | (sample ? kSymSample : 0)); }
};

struct Parser {
    Parser(Shader& s, const Vec<Token>& t, const Vec<uint32_t>& e) : sh(s), tk(t), ext(e) {}
    Shader& sh;
    const Vec<Token>& tk;
    const Vec<uint32_t>& ext;
    size_t p = 0, start = 0; // start: first token of the compilation unit
    uint32_t unit_syms = 0, unit_structs = 0, unit_blocks = 0, unit_io = 0; // those of earlier compilation units lie below
    Packing def_packing[2] = {Packing::kShared, Packing::kShared}; // layout(...) uniform; and layout(...) buffer;
    uint8_t def_major[2] = {1, 1}, def_xfb = 0, def_stream = 0; // layout(xfb_buffer = N, stream = N) out;
    Vec<uint32_t> counter_end; // per binding: offset of the next atomic counter
    Vec<uint32_t> unread;      // nodes of variables that are only written or whose size is taken
    bool coord_used = false, coord_decl = false; // gl_FragCoord used, and redeclared with the layout qualifiers
    uint8_t coord = 0;
    bool depth_used = false; // gl_FragDepth used, and redeclared with a depth layout
    uint8_t depth_decl = 0;
    bool pv_decl[2] = {false, false}, pv_alone = false; // gl_PerVertex redeclared, a member of it redeclared alone
    bool builtin = false, dead = false, failed = false;
    bool own_vertex = false; // lvalue() is below the index gl_InvocationID
    uint32_t cur_fn = kNone;
    bool saw_return = false; // the function body being parsed has a return statement
    int loops = 0, switches = 0, ifs = 0;
    uint32_t depth = 0;
    static constexpr uint32_t kMaxDepth = 128;
    struct DepthGuard {
        Parser& pr;
        bool ok;
        explicit DepthGuard(Parser& parser) : pr(parser), ok(parser.depth < kMaxDepth) {
            if (ok) ++pr.depth;
            else if (!pr.dead) {
                pr.error(pr.cur(), "maximum nesting depth exceeded");
                pr.dead = true;
            }
        }
        ~DepthGuard() {
            if (ok) --pr.depth;
        }
    };
    Vec<Ent> ents;
    Vec<uint32_t> marks;
    Vec<uint8_t> precf; // default float precision set, per scope level
    struct DefPrec {
        Type type;
        uint8_t prec;
    };
    Vec<DefPrec> precs;         // default precisions of GLSL ES 3, the last one of a type counts
    Vec<uint32_t> prec_marks;   // where those of a scope begin
    uint8_t decl_prec = 0;      // of the declaration being parsed

    // Token access
    const Token& cur() const { return tk[p]; }
    const Token& la(size_t k) const { return tk[p + k < tk.size() ? p + k : tk.size() - 1]; }
    bool is(T k) const { return tk[p].kind == k; }
    bool accept(T k) {
        if (!is(k) || dead) return false;
        ++p;
        return true;
    }
    void advance() {
        if (p + 1 < tk.size()) ++p;
    }

    // Diagnostics
    void error_at(uint32_t file, uint32_t line, uint32_t col, const char* m) {
        diag(sh.log, true, file, line, col, m);
        failed = true;
    }
    void error(const Token& t, const char* m) { error_at(t.file, t.line, t.col, m); }
    void error_n(uint32_t n, const char* m) { error_at(cur().file, sh.nodes[n].line, sh.nodes[n].col, m); }
    void warn(const Token& t, const char* m) { diag(sh.log, false, t.file, t.line, t.col, m); }
    void syntax(const char* what) {
        if (dead) return;
        Str s;
        if (is(T::kReserved)) {
            s << "reserved keyword '" << sh.names.str(cur().val) << "'";
            error(cur(), s.c_str());
            dead = true;
            return;
        }
        if (is(T::kIdent) && !sh.es && sh.version < 120) {
            const char* id = sh.names.str(cur().val);
            if (str_eq(id, "invariant") || str_eq(id, "centroid")) {
                s << "'" << id << "' requires GLSL 1.20";
                error(cur(), s.c_str());
                dead = true;
                return;
            }
        }
        s << "syntax error: " << what;
        if (is(T::kEof)) s << " at end of input";
        else if (is(T::kIdent)) s << " near '" << sh.names.str(cur().val) << "'";
        error(cur(), s.c_str());
        dead = true;
    }
    bool expect(T k, const char* what) {
        if (accept(k)) return true;
        syntax(what);
        return false;
    }
    const char* tname(const Type& t, Str& s) {
        type_str(sh, t, s);
        return s.c_str();
    }
    void type_error(uint32_t n, const char* pre, const Type& a, const char* mid = nullptr, const Type* b = nullptr) {
        Str s, ta, tb;
        s << pre << " '" << tname(a, ta) << "'";
        if (b) s << (mid ? mid : " and ") << "'" << tname(*b, tb) << "'";
        error_n(n, s.c_str());
    }

    // Scopes
    void push_scope() {
        marks.push(static_cast<uint32_t>(ents.size()));
        precf.push(precf.empty() ? 0 : precf.back());
        prec_marks.push(static_cast<uint32_t>(precs.size()));
    }
    void pop_scope() {
        ents.resize(marks.back());
        marks.pop();
        precf.pop();
        precs.resize(prec_marks.back());
        prec_marks.pop();
    }
    bool global() const { return marks.size() <= 2; }
    // GLSL 1.10 keeps function names apart from variables and types (GLSL 1.20 section 4.2.6 merges them)
    bool fn_namespace() const { return !sh.es && sh.version == 110; }
    const Ent* lookup(uint32_t name) const {
        for (size_t i = ents.size(); i-- > 0;)
            if (ents[i].name == name && !(ents[i].kind == kEntFn && fn_namespace())) return &ents[i];
        return nullptr;
    }
    const Ent* lookup_local(uint32_t name) const {
        for (size_t i = ents.size(); i-- > marks.back();)
            if (ents[i].name == name && !(ents[i].kind == kEntFn && fn_namespace())) return &ents[i];
        return nullptr;
    }
    void declare(uint32_t name, EntKind k, uint32_t id) { ents.push({name, k, id}); }

    // Nodes
    uint32_t node(NK k, const Type& t, const Token& at, uint32_t a = kNone, uint32_t b = kNone, uint32_t c = kNone,
                  uint32_t d = kNone, uint8_t op = 0) {
        Node n;
        n.kind = k, n.op = op, n.type = t, n.a = a, n.b = b, n.c = c, n.d = d;
        n.line = at.line, n.col = static_cast<uint16_t>(at.col);
        sh.nodes.push(n);
        return static_cast<uint32_t>(sh.nodes.size() - 1);
    }
    uint32_t node_at(NK k, const Type& t, uint32_t at, uint32_t a = kNone, uint32_t b = kNone, uint32_t c = kNone,
                     uint8_t op = 0) {
        Node n;
        n.kind = k, n.op = op, n.type = t, n.a = a, n.b = b, n.c = c;
        n.line = sh.nodes[at].line, n.col = sh.nodes[at].col;
        sh.nodes.push(n);
        return static_cast<uint32_t>(sh.nodes.size() - 1);
    }
    uint32_t err_node(const Token& at) { return node(NK::kConst, err_type(), at); }
    uint32_t list(const Vec<uint32_t>& v) {
        const uint32_t off = static_cast<uint32_t>(sh.lists.size());
        sh.lists.append(v.data(), v.size());
        return off;
    }
    uint32_t cnode(const Type& t, const uint32_t* v, uint32_t n, const Token& at) {
        const uint32_t off = static_cast<uint32_t>(sh.consts.size());
        sh.consts.append(v, n);
        return node(NK::kConst, t, at, off);
    }
    const Type& ty(uint32_t n) const { return sh.nodes[n].type; }
    bool is_const(uint32_t n) const { return sh.nodes[n].kind == NK::kConst && !ty(n).err(); }
    uint32_t cval(uint32_t n, uint32_t i = 0) const { return sh.consts[sh.nodes[n].a + i]; }
    bool erroneous(uint32_t n) const { return ty(n).err(); }

    bool v130() const { return !sh.es && sh.version >= 130; }
    bool int130() const { return v130() || ext[kExtGpuShader4]; } // integer types, operators and varyings
    bool allow_conv() const { return !sh.es && !sh.es3 && sh.version >= 120; }
    bool can_conv(const Type& from, const Type& to) const {
        return allow_conv() && conv_ok(from, to, ext[kExtGpuShader5]);
    }

    bool const_all(uint32_t n, float v) const {
        if (!is_const(n) || ty(n).base != Base::kFloat) return false;
        for (uint32_t i = 0; i < ty(n).rows; ++i)
            if (sh.consts[sh.nodes[n].a + i] != f2u(v)) return false;
        return true;
    }
    uint32_t fold(uint32_t n) {
        if (!failed) fold_node(sh, n);
        return n;
    }
    uint32_t conv(uint32_t n, const Type& to) {
        if (ty(n) == to || erroneous(n)) return n;
        Vec<uint32_t> a;
        a.push(n);
        return fold(node_at(NK::kCtor, to, n, kNone, list(a), 1));
    }

    // Expression typing
    uint32_t sym_ref(uint32_t sid, const Token& at);
    bool lvalue(uint32_t n, bool mark, const char* what);
    const Symbol* root(uint32_t n) const;
    uint8_t mem_flags(uint32_t n) const;
    void check_reads(uint32_t first);
    bool check_image(In in, uint32_t arg);
    bool check_gather(In in, const Vec<uint32_t>& args);
    bool check_stage_fn(In in, const Vec<uint32_t>& args);
    uint8_t stream_of(const Quals& q) const;
    uint32_t unary(Uop op, uint32_t a, const Token& at);
    uint32_t binary(Bop op, uint32_t l, uint32_t r, const Token& at);
    Type arith(Bop op, uint32_t& l, uint32_t& r, const Token& at);
    Type int_arith(Bop op, uint32_t& l, uint32_t& r, const Token& at);
    bool to_uint(uint32_t& l, uint32_t& r, Type& a, Type& b);
    // The only function found or, since GLSL 4.00, the one that converts fewer of n arguments than any other and none
    // that the other does not; kNone if it is ambiguous
    template <class F> uint32_t best_of(const Vec<uint32_t>& found, uint32_t n, const F& exact) const {
        if (found.size() == 1) return found[0];
        auto better = [&](uint32_t f, uint32_t g) {
            bool less = false;
            for (uint32_t i = 0; i < n; ++i) {
                if (!exact(f, i) && exact(g, i)) return false;
                less |= exact(f, i) && !exact(g, i);
            }
            return less;
        };
        for (uint32_t f : found) {
            bool first = ext[kExtGpuShader5];
            for (uint32_t g : found) first = first && (f == g || better(f, g));
            if (first) return f;
        }
        return kNone;
    }
    uint32_t logical(T op, uint32_t l, uint32_t r, const Token& at);
    uint32_t assign(Bop op, uint32_t l, uint32_t r, const Token& at);
    uint32_t ternary(uint32_t c, uint32_t a, uint32_t b, const Token& at);
    uint32_t index(uint32_t base, uint32_t idx, const Token& at);
    uint32_t field(uint32_t base, const Token& name);
    uint32_t block_member(uint32_t block, uint32_t sym, const Token& at);
    uint32_t ctor(const Type& t, Vec<uint32_t>& args, const Token& at);
    uint32_t call(uint32_t name, Vec<uint32_t>& args, const Token& at);
    uint32_t user_call(uint32_t name, Vec<uint32_t>& args, const Token& at);
    uint32_t sub_call(uint32_t sid, const Token& at);
    Member* unsized_member(uint32_t n);
    void note_index(uint32_t base, uint32_t idx);

    // Grammar
    uint32_t expr();
    uint32_t assignment();
    uint32_t conditional();
    uint32_t binop(int min);
    uint32_t unary_expr();
    uint32_t postfix();
    uint32_t primary();
    void call_args(Vec<uint32_t>& args);
    uint32_t seq_folds = 0; // constant sequences folded so far
    static constexpr int32_t kBadInt = -0x7fffffff - 1; // const_int() result after a reported error
    int32_t const_int(const char* what);

    bool type_start(size_t k = 0) const;
    bool qual_start() const;
    bool parse_quals(Quals& q);
    bool parse_layout(Quals& q, uint8_t member = 0);
    bool layout_value(uint32_t& out);
    uint8_t xfb_buffer(const Quals& q, uint8_t def);
    uint8_t check_component(const Quals& q, const Type& t, const Token& nm);
    bool check_layout(const Quals& q);
    uint32_t init_list(Type t);
    // GLSL 4.20: qualifiers in any order and the other changes of GL_ARB_shading_language_420pack
    bool relaxed() const { return ext[kExt420Pack]; }
    bool any_order() const { return relaxed() || sh.es3 >= 310; }
    void uniform_block(const Quals& q);
    void stage_layout(const Quals& q);
    void local_size(const Quals& q);
    void opaque_uniform(const Quals& q, const Type& t, const Token& nm, Symbol& s);
    void tess_layout(const Quals& q);
    // Arrays with an element per vertex, inputs or outputs
    int32_t vertex_count(bool out) const;
    void set_vertices(bool out, const Token& at);
    int32_t vertex_size(bool out, int32_t n, const Token& at);
    int32_t vertex_len[2] = {0, 0}; // explicit sizes of earlier arrays
    void io_block(const Quals& q);
    const char* view_ext(const Symbol& s) const;
    void need_ext(const Token& at, const Symbol& s, const char* ext_name);
    void per_vertex(const Quals& q, const Vec<Symbol>& mem, const Token& nm);
    bool io_base_ok(const Type& t) const;
    bool block_members(const Quals& q, Vec<Member>& mem);
    Type parse_type(uint8_t& prec, bool allow_array = true);
    Type struct_spec();
    Type array_suffix(Type t);
    uint8_t check_prec(const Type& t, uint8_t prec, const Token& at);

    void external();
    uint32_t declaration(const Quals& q, const Type& t, uint8_t prec, const Token& at);
    uint32_t declarator(const Quals& q, Type t, const Token& name, bool local);
    uint32_t max_elems(Bi b) const;
    void sum_distances(const Token& name);
    void redeclare_builtin(const Quals& q, const Type& t, const Token& name, uint32_t init);
    void check_io_type(const Quals& q, const Type& t, const Token& name);
    uint32_t switch_stmt();
    void function(const Type& ret, const Token& name, const Quals* sub = nullptr);
    void subroutine(Quals& q, const Token& at);
    bool subroutine_types(Quals& q);
    uint32_t sub_name(uint32_t name);
    void check_subroutine(uint32_t fid, const Token& at);
    void subroutine_bodies();
    uint32_t statement(bool new_scope = true);
    uint32_t compound(bool new_scope);
    uint32_t simple_or_decl();
    uint32_t condition();
    bool stmt_is_decl() const;
    void precision_stmt();
    void default_precisions();
    static uint8_t prec_qual(T k) { return k == T::kLowp ? kPrecLow : k == T::kMediump ? kPrecMedium : k == T::kHighp ? kPrecHigh : 0; }
    // What a precision statement names for t
    static Type prec_type(const Type& t) { return has_opaque(t) ? t.base_elem() : mk(t.integer() ? Base::kInt : t.base); }
    static bool has_opaque(const Type& t) { return t.base == Base::kSampler || t.base == Base::kImage || t.base == Base::kAtomic; }
    void es3_type(const Quals& q, const Type& t, const Token& nm);
    void invariant_stmt();
    void precise_stmt();

    void run(bool prelude);
    void resolve_prototypes();
    void finish();
};

// ---- Expression typing ----

uint32_t Parser::sym_ref(uint32_t sid, const Token& at) {
    Symbol& s = sh.syms[sid];
    s.flags |= kSymUsed;
    if (s.hidden) error(at, "not a member of the redeclared gl_PerVertex");
    if (s.bi == Bi::kGroupSize && !sh.local_size[0]) error(at, "gl_WorkGroupSize used before the declaration of the local size");
    if (const char* x = s.qual == Qual::kVertIn ? view_ext(s) : nullptr) need_ext(at, s, x);
    if (s.bi == Bi::kHelper && !ext[kExtEs31]) need_ext(at, s, "GL_ARB_ES3_1_compatibility");
    coord_used |= s.bi == Bi::kFragCoord;
    depth_used |= s.bi == Bi::kFragDepth;
    if (const bool in = s.qual == Qual::kVertIn; sh.stage != Stage::kFragment && per_vertex_member(s.bi) && !pv_decl[in]) sh.per_vertex_bare[in] = true;
    if (s.qual == Qual::kConst && s.value != kNone) {
        const uint32_t n = node(NK::kConst, s.type, at, s.value);
        return n;
    }
    return node(NK::kVar, s.type, at, sid);
}

// Extension that gl_Layer, gl_ViewportIndex and gl_CullDistance need in this stage and which is not enabled, null when none
const char* Parser::view_ext(const Symbol& s) const {
    if (s.bi == Bi::kCullDistance) return ext[kExtCullDist] ? nullptr : "GL_ARB_cull_distance";
    if (s.bi != Bi::kLayer && s.bi != Bi::kViewport) return nullptr;
    if (sh.stage == Stage::kFragment) return ext[kExtFragLayer] ? nullptr : "GL_ARB_fragment_layer_viewport";
    if (sh.stage == Stage::kGeometry) return s.bi == Bi::kLayer || ext[kExtViewport] ? nullptr : "GL_ARB_viewport_array";
    if (s.bi == Bi::kLayer) return ext[kExtVsLayer] ? nullptr : "GL_AMD_vertex_shader_layer";
    return ext[kExtVsViewport] ? nullptr : "GL_AMD_vertex_shader_viewport_index";
}

void Parser::need_ext(const Token& at, const Symbol& s, const char* ext_name) {
    Str m;
    m << sh.names.str(s.name) << " requires '#extension " << ext_name << '\'';
    error(at, m.c_str());
}

// The variable an expression selects a part of, null for values
const Symbol* Parser::root(uint32_t n) const {
    while (sh.nodes[n].kind == NK::kIndex || sh.nodes[n].kind == NK::kField || sh.nodes[n].kind == NK::kSwizzle) n = sh.nodes[n].a;
    return sh.nodes[n].kind == NK::kVar ? &sh.syms[sh.nodes[n].a] : nullptr;
}

// Memory qualifiers of the buffer variable or image an expression selects
uint8_t Parser::mem_flags(uint32_t n) const {
    uint8_t f = 0;
    for (;; n = sh.nodes[n].a) {
        const Node& x = sh.nodes[n];
        if (x.kind == NK::kVar) return static_cast<uint8_t>(f | sh.syms[x.a].mem);
        if (x.kind == NK::kField) f |= member(sh, ty(x.a), x.b).mem;
        else if (x.kind != NK::kIndex && x.kind != NK::kSwizzle) return f;
    }
}

// Reports reads of writeonly variables among the nodes from first on
void Parser::check_reads(uint32_t first) {
    Vec<uint8_t> inner;
    if (!inner.resize(sh.nodes.size())) return;
    auto part = [&](NK k) { return k == NK::kIndex || k == NK::kField || k == NK::kSwizzle; };
    for (uint32_t i = first; i < sh.nodes.size(); ++i)
        if (part(sh.nodes[i].kind)) inner[sh.nodes[i].a] = 1;
    for (uint32_t n : unread) inner[n] = 1;
    for (uint32_t i = first; i < sh.nodes.size(); ++i) {
        const NK k = sh.nodes[i].kind;
        if (inner[i] || (k != NK::kVar && !part(k)) || !(mem_flags(i) & kMemWriteOnly)) continue;
        const Symbol* s = root(i);
        if (!s || s->qual != Qual::kBuffer) continue;
        Str m;
        m << "read of writeonly variable '" << sh.names.str(s->name) << "'";
        error_n(i, m.c_str());
    }
}

// Validates an l-value and marks written symbols
bool Parser::lvalue(uint32_t n, bool mark, const char* what) {
    const Node nd = sh.nodes[n];
    if (const Symbol* s = root(n); s && s->qual == Qual::kBuffer && (mem_flags(n) & kMemReadOnly)) {
        Str m;
        m << what << " to readonly variable '" << sh.names.str(s->name) << "'";
        error_n(n, m.c_str());
        return false;
    }
    switch (nd.kind) {
    case NK::kVar: {
        Symbol& s = sh.syms[nd.a];
        const char* why = nullptr;
        if (s.qual == Qual::kConst) why = "constant";
        else if (s.qual == Qual::kUniform) why = "uniform";
        else if (s.qual == Qual::kAttribute) why = "attribute";
        else if (s.qual == Qual::kVertIn || s.qual == Qual::kPatchIn) why = "shader input";
        else if (s.qual == Qual::kVertOut && !own_vertex) why = "all vertices of the control shader output";
        else if (s.qual == Qual::kVarying && sh.stage == Stage::kFragment) why = "fragment shader varying";
        else if (s.flags & kSymReadOnly) why = (s.flags & kSymParam) ? "read-only parameter" : (s.flags & kSymBuiltin) ? "read-only built-in variable" : "constant";
        else if (has_sampler(sh, s.type)) why = opaque_name(s.type);
        if (why) {
            Str m;
            m << what << " to " << why << " '" << sh.names.str(s.name) << "'";
            error_n(n, m.c_str());
            return false;
        }
        if (mark) {
            s.flags |= kSymWritten;
            if ((s.flags & kSymGlobal) && cur_fn != kNone) sh.fns[cur_fn].flags |= kFnWritesGlobals;
        }
        return true;
    }
    case NK::kIndex:
        if (const Node& b = sh.nodes[nd.a]; b.kind == NK::kVar && sh.syms[b.a].qual == Qual::kVertOut) {
            const Node& v = sh.nodes[nd.b];
            own_vertex = v.kind == NK::kVar && sh.syms[v.a].bi == Bi::kInvocationId;
            if (!own_vertex) {
                error_n(n, "control shader outputs are only written at the index gl_InvocationID");
                return false;
            }
            const bool ok = lvalue(nd.a, mark, what);
            own_vertex = false;
            return ok;
        }
        return lvalue(nd.a, mark, what);
    case NK::kField: return lvalue(nd.a, mark, what);
    case NK::kSwizzle: {
        for (uint8_t i = 0; i < nd.op; ++i)
            for (uint8_t j = 0; j < i; ++j)
                if (swz_comp(static_cast<uint8_t>(nd.b), i) == swz_comp(static_cast<uint8_t>(nd.b), j)) {
                    error_n(n, "l-value swizzle contains duplicate components");
                    return false;
                }
        return lvalue(nd.a, mark, what);
    }
    default:
        if (!erroneous(n)) {
            Str m;
            m << what << " requires an l-value";
            error_n(n, m.c_str());
        }
        return false;
    }
}

uint32_t Parser::unary(Uop op, uint32_t a, const Token& at) {
    if (erroneous(a)) return a;
    const Type t = ty(a);
    if (op == kNot) {
        if (t != mk(Base::kBool)) {
            type_error(a, "'!' requires a boolean scalar, found", t);
            return err_node(at);
        }
        return fold(node(NK::kUnary, t, at, a, kNone, kNone, kNone, op));
    }
    if (op == kBitNot) {
        if (!int130()) {
            error(at, "operator '~' requires GLSL 1.30");
            return err_node(at);
        }
        if (!t.integer() || t.arr()) {
            type_error(a, "'~' requires an integer operand, found", t);
            return err_node(at);
        }
        return fold(node(NK::kUnary, t, at, a, kNone, kNone, kNone, op));
    }
    if (!t.numeric() || t.arr()) {
        type_error(a, "arithmetic unary operator on", t);
        return err_node(at);
    }
    if (op == kNeg) return fold(node(NK::kUnary, t, at, a, kNone, kNone, kNone, op));
    if (!lvalue(a, true, op == kPreInc || op == kPostInc ? "increment" : "decrement")) return err_node(at);
    return node(NK::kUnary, t, at, a, kNone, kNone, kNone, op);
}

// Operands of different signedness become unsigned (GL_ARB_gpu_shader5)
bool Parser::to_uint(uint32_t& l, uint32_t& r, Type& a, Type& b) {
    if (!ext[kExtGpuShader5] || !a.integer() || !b.integer() || a.base == b.base) return false;
    if (a.base == Base::kInt) l = conv(l, a = a.with(Base::kUint));
    else r = conv(r, b = b.with(Base::kUint));
    return true;
}

// Result type of + - * / after implicit conversion; converts l/r in place
Type Parser::arith(Bop op, uint32_t& l, uint32_t& r, const Token& at) {
    if (op >= kMod) return int_arith(op, l, r, at);
    Type a = ty(l), b = ty(r);
    if (!a.numeric() || !b.numeric() || a.arr() || b.arr()) {
        type_error(l, "invalid operands to arithmetic operator:", a, " and ", &b);
        return err_type();
    }
    if (a.base != b.base && !to_uint(l, r, a, b)) {
        if (b.base == Base::kFloat && allow_conv()) l = conv(l, a = a.with(Base::kFloat));
        else if (a.base == Base::kFloat && allow_conv()) r = conv(r, b = b.with(Base::kFloat));
        else {
            type_error(l, "operand types do not match:", a, " and ", &b);
            return err_type();
        }
    }
    if (a.scalar()) return b;
    if (b.scalar()) return a;
    if (op == kMul && (a.matrix() || b.matrix())) {
        if (a.matrix() && b.matrix() && a.cols == b.rows) return mk(Base::kFloat, a.rows, b.cols);
        if (a.vector() && b.matrix() && a.rows == b.rows) return mk(Base::kFloat, b.cols);
        if (a.matrix() && b.vector() && a.cols == b.rows) return mk(Base::kFloat, a.rows);
    } else if (a == b) {
        return a;
    }
    type_error(l, "incompatible operand shapes:", a, " and ", &b);
    return err_type();
}

// Result type of % << >> & | ^ (GLSL 1.30 section 5.9): no implicit conversions but the one to unsigned
Type Parser::int_arith(Bop op, uint32_t& l, uint32_t& r, const Token& at) {
    Type a = ty(l), b = ty(r);
    if (!int130()) {
        error(at, "integer operators '%', '<<', '>>', '&', '|' and '^' require GLSL 1.30");
        return err_type();
    }
    if (!a.integer() || !b.integer() || a.arr() || b.arr()) {
        type_error(l, "integer operator requires integer operands, found", a, " and ", &b);
        return err_type();
    }
    const bool shift = op == kShl || op == kShr;
    if (!shift && a.base != b.base && !to_uint(l, r, a, b)) {
        type_error(l, "operands differ in signedness:", a, " and ", &b);
        return err_type();
    }
    if (a.rows == b.rows || b.scalar()) return a;
    if (a.scalar() && !shift) return b;
    type_error(l, "incompatible operand shapes:", a, " and ", &b);
    return err_type();
}

uint32_t Parser::binary(Bop op, uint32_t l, uint32_t r, const Token& at) {
    if (erroneous(l) || erroneous(r)) return err_node(at);
    Type a = ty(l), b = ty(r);
    if (op == kXor) {
        if (a != mk(Base::kBool) || b != mk(Base::kBool)) {
            type_error(l, "'^^' requires boolean scalars, found", a, " and ", &b);
            return err_node(at);
        }
        return fold(node(NK::kBinary, a, at, l, r, kNone, kNone, op));
    }
    if (op == kEq || op == kNe) {
        if (a.basic() && b.basic() && a.base != b.base && !a.arr() && !b.arr()) {
            if (can_conv(a, b)) l = conv(l, a = b);
            else if (can_conv(b, a)) r = conv(r, b = a);
        }
        if (a != b && !(a.base == Base::kStruct && b.base == Base::kStruct && a == b)) {
            type_error(l, "cannot compare", a, " with ", &b);
            return err_node(at);
        }
        if (has_sampler(sh, a) || a.base == Base::kVoid) {
            type_error(l, "cannot compare values of type", a);
            return err_node(at);
        }
        if (a.arr() && (sh.es || sh.version < 120)) {
            error_n(l, "array comparison requires GLSL 1.20");
            return err_node(at);
        }
        return fold(node(NK::kBinary, mk(Base::kBool), at, l, r, kNone, kNone, op));
    }
    if (op == kLt || op == kGt || op == kLe || op == kGe) {
        if (a.scalar() && b.scalar() && a.numeric() && b.numeric() && a.base != b.base) {
            if (can_conv(a, b)) l = conv(l, a = b);
            else if (can_conv(b, a)) r = conv(r, b = a);
        }
        if (!a.scalar() || !a.numeric() || a != b) {
            type_error(l, "relational operator requires matching int or float scalars, found", a, " and ", &b);
            return err_node(at);
        }
        return fold(node(NK::kBinary, mk(Base::kBool), at, l, r, kNone, kNone, op));
    }
    const Type rt = arith(op, l, r, at);
    if (rt.err()) return err_node(at);
    return fold(node(NK::kBinary, rt, at, l, r, kNone, kNone, op));
}

uint32_t Parser::logical(T op, uint32_t l, uint32_t r, const Token& at) {
    if (erroneous(l) || erroneous(r)) return err_node(at);
    if (ty(l) != mk(Base::kBool) || ty(r) != mk(Base::kBool)) {
        type_error(l, "logical operator requires boolean scalars, found", ty(l), " and ", &ty(r));
        return err_node(at);
    }
    if (is_const(l)) {
        const bool v = cval(l) != 0;
        if (op == T::kAndAnd) return v ? r : l;
        return v ? l : r;
    }
    return node(op == T::kAndAnd ? NK::kAnd : NK::kOr, mk(Base::kBool), at, l, r);
}

uint32_t Parser::assign(Bop op, uint32_t l, uint32_t r, const Token& at) {
    // Whole interface blocks copy member by member, which other implementations accept
    if (const Node a = sh.nodes[l], b = sh.nodes[r]; op == kAssignOp && a.kind == NK::kIoBlock && b.kind == NK::kIoBlock) {
        const IoBlock x = sh.io_blocks[a.a], y = sh.io_blocks[b.a];
        bool same = !a.type.arr() && !b.type.arr() && x.name == y.name && x.count == y.count;
        for (uint32_t k = 0; same && k < x.count; ++k) same = sh.syms[x.first + k].name == sh.syms[y.first + k].name;
        uint32_t all = kNone;
        for (uint32_t k = 0; same && k < x.count; ++k) {
            const uint32_t d = block_member(l, x.first + k, at), s = block_member(r, y.first + k, at);
            const uint32_t n = assign(op, d, s, at);
            all = all == kNone ? n : node(NK::kComma, ty(n), at, all, n);
        }
        if (same) return all;
    }
    if (erroneous(l) || erroneous(r)) return err_node(at);
    if (!lvalue(l, true, "assignment")) return err_node(at);
    if (op == kAssignOp) unread.push(l);
    const Type lt = ty(l);
    if (lt.arr() && lt.length() < 0) {
        error_n(l, "implicitly sized array cannot be assigned");
        return err_node(at);
    }
    if (op != kAssignOp) {
        uint32_t l2 = l;
        const Type rt = arith(op, l2, r, at);
        if (rt.err()) return err_node(at);
        if (rt != lt || l2 != l) {
            type_error(l, "compound assignment result type", rt, " does not match ", &lt);
            return err_node(at);
        }
        return node(NK::kAssign, lt, at, l, r, kNone, kNone, op);
    }
    if (lt.arr() && (sh.es || sh.version < 120)) {
        error_n(l, "array assignment requires GLSL 1.20");
        return err_node(at);
    }
    if (can_conv(ty(r), lt)) r = conv(r, lt);
    if (ty(r) != lt) {
        type_error(r, "cannot assign", ty(r), " to ", &lt);
        return err_node(at);
    }
    return node(NK::kAssign, lt, at, l, r, kNone, kNone, kAssignOp);
}

uint32_t Parser::ternary(uint32_t c, uint32_t a, uint32_t b, const Token& at) {
    if (erroneous(c) || erroneous(a) || erroneous(b)) return err_node(at);
    if (ty(c) != mk(Base::kBool)) {
        type_error(c, "condition of '?:' must be a boolean scalar, found", ty(c));
        return err_node(at);
    }
    if (can_conv(ty(a), ty(b))) a = conv(a, ty(b));
    else if (can_conv(ty(b), ty(a))) b = conv(b, ty(a));
    if (ty(a) != ty(b)) {
        type_error(a, "'?:' branches have different types", ty(a), " and ", &ty(b));
        return err_node(at);
    }
    // Void branches (calls for their side effects) are accepted as other implementations do.
    if (has_sampler(sh, ty(a)) || (ty(a).arr() && (sh.es || sh.version < 120))) {
        type_error(a, "invalid '?:' operand type", ty(a));
        return err_node(at);
    }
    if (is_const(c)) return cval(c) ? a : b;
    return node(NK::kCond, ty(a), at, c, a, b);
}

// Tracks constant / dynamic indexing of a variable for array sizing and link-time I/O allocation
// The member of a storage block that node n names, if it is an array without a size
Member* Parser::unsized_member(uint32_t n) {
    const Node& nd = sh.nodes[n];
    if (!ty(n).unsized()) return nullptr;
    if (nd.kind == NK::kField) return &sh.members[sh.structs[ty(nd.a).strct].first + nd.b];
    if (nd.kind != NK::kVar || sh.syms[nd.a].block == kNone || sh.syms[nd.a].memb == kNone) return nullptr;
    return &sh.members[sh.structs[sh.blocks[sh.syms[nd.a].block].strct].first + sh.syms[nd.a].memb];
}

void Parser::note_index(uint32_t base, uint32_t idx) {
    if (Member* m = unsized_member(base)) {
        if (!is_const(idx)) m->dyn_index = true;
        else if (static_cast<int32_t>(cval(idx)) > m->max_index) m->max_index = static_cast<int32_t>(cval(idx));
    }
    uint32_t n = base;
    while (sh.nodes[n].kind == NK::kIndex || sh.nodes[n].kind == NK::kField || sh.nodes[n].kind == NK::kSwizzle)
        n = sh.nodes[n].a;
    if (sh.nodes[n].kind != NK::kVar) return;
    Symbol& s = sh.syms[sh.nodes[n].a];
    // Vertices are selected by the operand itself
    if (n == base && vertex_qual(s.qual)) {
        if (is_const(idx) && static_cast<int32_t>(cval(idx)) > s.max_vertex) s.max_vertex = static_cast<int32_t>(cval(idx));
        return;
    }
    const bool dim = index_depth(sh, base) == sized_dim(sh, s);
    if (!is_const(idx)) s.flags |= kSymDynIndex;
    else if (dim && static_cast<int32_t>(cval(idx)) > s.max_index) s.max_index = static_cast<int32_t>(cval(idx));
}

uint32_t Parser::index(uint32_t base, uint32_t idx, const Token& at) {
    if (erroneous(base) || erroneous(idx)) return err_node(at);
    const Type bt = ty(base);
    if (sh.nodes[base].kind == NK::kIoBlock && !bt.arr()) {
        error(at, "interface block is not an array");
        return err_node(at);
    }
    if (!ty(idx).integer() || !ty(idx).scalar()) {
        type_error(idx, "array index must be an integer scalar, found", ty(idx));
        return err_node(at);
    }
    Type rt;
    uint32_t size;
    if (bt.arr()) rt = bt.elem(), size = bt.length() > 0 ? static_cast<uint32_t>(bt.length()) : 0;
    else if (bt.matrix()) rt = bt.col(), size = bt.cols;
    else if (bt.vector()) rt = mk(bt.base), size = bt.rows;
    else {
        type_error(base, "subscripted value is not an array, matrix or vector:", bt);
        return err_node(at);
    }
    if (is_const(idx)) {
        const int32_t v = static_cast<int32_t>(cval(idx));
        // GLSL 1.10 section 7.6: implicitly sized gl_TexCoord holds at most gl_MaxTextureCoords
        const Node& bn = sh.nodes[base];
        const bool inner = bn.kind == NK::kIndex && sh.nodes[bn.a].kind == NK::kVar && sized_dim(sh, sh.syms[sh.nodes[bn.a].a]) == 1;
        const Node& b = inner ? sh.nodes[bn.a] : bn;
        if (!size && b.kind == NK::kVar && vertex_qual(sh.syms[b.a].qual) && &b == &bn) // until the layout is known
            size = sh.stage == Stage::kGeometry ? 6 : sh.opt.max_patch_vertices;
        if (!size && b.kind == NK::kVar && sh.syms[b.a].bi == Bi::kTexCoord) size = sh.opt.max_texture_coords;
        if (!size && b.kind == NK::kVar && is_distance(sh.syms[b.a].bi)) size = max_elems(sh.syms[b.a].bi);
        if (v < 0 || (size && static_cast<uint32_t>(v) >= size)) {
            Str m;
            m << "index " << v << " out of range";
            error_n(idx, m.c_str());
            return err_node(at);
        }
    } else {
        // Also gl_TexCoord: a variable index needs a sized redeclaration (GLSL 1.10 section 7.6)
        const Symbol* bs = root(base);
        const Node& bb = sh.nodes[base];
        const bool verts = bb.kind == NK::kIoBlock && sh.io_blocks[bb.a].qual == Qual::kVertOut; // another shader may have the layout
        if (bt.length() < 0 && !verts && !(bs && (bs->qual == Qual::kBuffer || bs->qual == Qual::kVertOut))) {
            error_n(idx, "implicitly sized array indexed with a non-constant expression");
            return err_node(at);
        }
        // Desktop GLSL before 1.30 allows non-constant indices into plain sampler arrays (as Mesa)
        const bool samp_dyn = (rt.base == Base::kImage && !sh.es3) || rt.base == Base::kAtomic || (ext[kExtGpuShader5] && bt.arr() && has_sampler(sh, rt)) || (!sh.es && sh.version < 130 && bt.arr() && rt.base == Base::kSampler);
        if (const Node& b = sh.nodes[base]; b.kind == NK::kVar && sh.syms[b.a].block != kNone && sh.syms[b.a].memb == kNone && !ext[kExtGpuShader5]) {
            error_n(idx, "block arrays must be indexed with constant expressions");
            return err_node(at);
        }
        if (has_sampler(sh, rt) && !samp_dyn) {
            error_n(idx, rt.base == Base::kImage ? "image arrays must be indexed with constant expressions" : "sampler arrays must be indexed with constant expressions");
            return err_node(at);
        }
        if (sh.es3 && bs && bs->qual == Qual::kFragOut && bt.arr()) {
            error_n(idx, "fragment shader output arrays must be indexed with constant expressions");
            return err_node(at);
        }
    }
    if (sh.nodes[base].kind == NK::kIoBlock)
        return node(NK::kIoBlock, rt, at, sh.nodes[base].a, idx, sh.nodes[base].b != kNone ? base : kNone);
    note_index(base, idx);
    return fold(node(NK::kIndex, rt, at, base, idx));
}

// Member sym of the interface block instance node block, with the instance indices applied outermost first
uint32_t Parser::block_member(uint32_t block, uint32_t sym, const Token& at) {
    Vec<uint32_t> idx;
    for (uint32_t n = block; n != kNone && sh.nodes[n].b != kNone; n = sh.nodes[n].c) idx.push(sh.nodes[n].b);
    uint32_t v = sym_ref(sym, at);
    for (size_t i = idx.size(); i-- > 0;) v = index(v, idx[i], at);
    return v;
}

uint32_t Parser::field(uint32_t base, const Token& nm) {
    if (erroneous(base)) return base;
    const Type bt = ty(base);
    const char* s = sh.names.str(nm.val);
    if (const Node b = sh.nodes[base]; b.kind == NK::kIoBlock) {
        const IoBlock& io = sh.io_blocks[b.a];
        if (bt.arr()) {
            error(nm, "members of an interface block array need an index");
            return err_node(nm);
        }
        for (uint32_t k = io.first; k < io.first + io.count; ++k) {
            if (sh.syms[k].io_name == nm.val) return block_member(base, k, nm);
        }
        Str m;
        m << "no member named '" << s << "' in interface block";
        error(nm, m.c_str());
        return err_node(nm);
    }
    if (bt.base == Base::kStruct && !bt.arr()) {
        const Struct& st = sh.structs[bt.strct];
        for (uint32_t i = 0; i < st.count; ++i)
            if (sh.members[st.first + i].name == nm.val)
                return fold(node(NK::kField, sh.members[st.first + i].type, nm, base, i));
        Str m;
        m << "no member named '" << s << "' in struct";
        error(nm, m.c_str());
        return err_node(nm);
    }
    if (!bt.vector() && !(relaxed() && bt.scalar())) {
        Str m, tn;
        m << "cannot select '" << s << "' from '" << tname(bt, tn) << "'";
        error(nm, m.c_str());
        return err_node(nm);
    }
    constexpr const char* kSets[] = {"xyzw", "rgba", "stpq"};
    int set = -1;
    uint8_t c[4] = {0, 0, 0, 0}, n = 0;
    bool bad = false;
    for (const char* q = s; *q; ++q) {
        int found = -1, fs = -1;
        for (int k = 0; k < 3 && found < 0; ++k)
            for (int j = 0; j < 4; ++j)
                if (kSets[k][j] == *q) found = j, fs = k;
        if (found < 0 || (set >= 0 && fs != set) || n >= 4 || found >= bt.rows) {
            bad = true;
            break;
        }
        set = fs;
        c[n++] = static_cast<uint8_t>(found);
    }
    if (bad || !n) {
        Str m;
        m << "invalid swizzle '" << s << "'";
        error(nm, m.c_str());
        return err_node(nm);
    }
    for (uint8_t k = n; k < 4; ++k) c[k] = c[n - 1];
    return fold(node(NK::kSwizzle, mk(bt.base, n), nm, base, swz(c[0], c[1], c[2], c[3]), kNone, kNone, n));
}

uint32_t Parser::ctor(const Type& t, Vec<uint32_t>& args, const Token& at) {
    for (uint32_t a : args)
        if (erroneous(a)) return err_node(at);
    Str tn;
    if (has_sampler(sh, t) || t.base == Base::kVoid) {
        Str m;
        m << "cannot construct '" << tname(t, tn) << "'";
        error(at, m.c_str());
        return err_node(at);
    }
    if (args.empty()) {
        error(at, "constructor requires arguments");
        return err_node(at);
    }
    Type rt = t;
    if (t.arr()) {
        if (sh.es || sh.version < 120) {
            error(at, "array constructors require GLSL 1.20");
            return err_node(at);
        }
        if (rt.length() < 0) rt = rt.with_length(static_cast<int32_t>(args.size()));
        if (static_cast<uint32_t>(rt.length()) != args.size()) {
            error(at, "wrong number of arguments to array constructor");
            return err_node(at);
        }
        for (uint32_t& a : args) {
            if (can_conv(ty(a), t.elem())) a = conv(a, t.elem());
            if (ty(a) != t.elem()) {
                type_error(a, "array constructor argument type", ty(a), " does not match ", &rt);
                return err_node(at);
            }
        }
    } else if (t.base == Base::kStruct) {
        const Struct& st = sh.structs[t.strct];
        if (args.size() != st.count) {
            error(at, "wrong number of arguments to structure constructor");
            return err_node(at);
        }
        for (uint32_t i = 0; i < st.count; ++i) {
            const Type mt = sh.members[st.first + i].type;
            if (can_conv(ty(args[i]), mt)) args[i] = conv(args[i], mt);
            if (ty(args[i]) != mt) {
                type_error(args[i], "structure constructor argument", ty(args[i]), " does not match member type ", &mt);
                return err_node(at);
            }
        }
    } else {
        const uint32_t need = t.rows * t.cols;
        uint32_t have = 0;
        for (size_t i = 0; i < args.size(); ++i) {
            const Type a = ty(args[i]);
            if (!a.basic() || a.arr()) {
                type_error(args[i], "invalid constructor argument of type", a);
                return err_node(at);
            }
            if (have >= need && !(t.scalar() && i == 0)) {
                error_n(args[i], "too many arguments to constructor");
                return err_node(at);
            }
            if (t.matrix() && a.matrix() && args.size() > 1) {
                error_n(args[i], "matrix constructor argument cannot be a matrix unless it is the only argument");
                return err_node(at);
            }
            have += a.rows * a.cols;
        }
        const Type a0 = ty(args[0]);
        const bool single = args.size() == 1 && (a0.scalar() || (t.matrix() && a0.matrix()));
        if (t.matrix() && a0.matrix() && args.size() == 1 && !sh.es && sh.version < 120) {
            error(at, "constructing a matrix from a matrix requires GLSL 1.20");
            return err_node(at);
        }
        if (!single && !t.scalar() && have < need) {
            error(at, "not enough data provided for constructor");
            return err_node(at);
        }
    }
    const uint32_t n = node(NK::kCtor, rt, at, kNone, list(args), static_cast<uint32_t>(args.size()));
    return fold(n);
}

// Name without what sub_name() puts in front of it
static const char* shown(const char* s) {
    const char* from = s;
    for (; *s; ++s)
        if (*s == ' ') from = s + 1;
    return from;
}

uint32_t Parser::user_call(uint32_t name, Vec<uint32_t>& args, const Token& at) {
    Vec<uint32_t> found;
    for (int pass = 0; pass < (allow_conv() ? 2 : 1) && found.empty(); ++pass) {
        for (uint32_t f = 0; f < sh.fns.size(); ++f) {
            const Function& fn = sh.fns[f];
            if (fn.name != name || fn.nparams != args.size() || !(fn.flags & kFnVisible)) continue;
            bool ok = true;
            for (uint32_t i = 0; i < fn.nparams && ok; ++i) {
                const Symbol& ps = sh.syms[sh.lists[fn.params + i]];
                const Type& a = ty(args[i]);
                if (ps.type == a) continue;
                if (!pass) ok = false;
                else if (ps.qual == Qual::kOut) ok = can_conv(ps.type, a);
                else if (ps.qual == Qual::kInout) ok = false;
                else ok = can_conv(a, ps.type);
            }
            if (ok) found.push(f);
        }
    }
    auto exact = [&](uint32_t f, uint32_t i) { return sh.syms[sh.lists[sh.fns[f].params + i]].type == ty(args[i]); };
    const uint32_t best = best_of(found, static_cast<uint32_t>(args.size()), exact);
    if (found.empty()) {
        Str m;
        m << "no matching overload for call to '" << shown(sh.names.str(name)) << "'";
        error(at, m.c_str());
        return err_node(at);
    }
    if (best == kNone) {
        Str m;
        m << "ambiguous call to overloaded function '" << sh.names.str(name) << "'";
        error(at, m.c_str());
        return err_node(at);
    }
    const Function fn = sh.fns[best];
    for (uint32_t i = 0; i < fn.nparams; ++i) {
        const Symbol& ps = sh.syms[sh.lists[fn.params + i]];
        if (ps.qual == Qual::kOut || ps.qual == Qual::kInout) {
            if (!lvalue(args[i], true, "out parameter")) return err_node(at);
            if (ps.qual == Qual::kOut) unread.push(args[i]);
        } else {
            // Access rights and ordering of an image cannot be dropped, restrict can (GL_ARB_shader_image_load_store)
            if (ps.type.base == Base::kImage && (mem_flags(args[i]) & ~ps.mem & ~kMemRestrict)) {
                error_n(args[i], "image argument has memory qualifiers the parameter does not have");
                return err_node(at);
            }
            args[i] = conv(args[i], ps.type);
        }
    }
    if (cur_fn != kNone) sh.edges.push({cur_fn, best});
    return node(NK::kCall, fn.ret, at, best, list(args), static_cast<uint32_t>(args.size()));
}

// A subroutine uniform, whose only use is to be called: the function of its type gets the index before the arguments
uint32_t Parser::sub_call(uint32_t sid, const Token& at) {
    uint32_t n = sym_ref(sid, at);
    while (ty(n).arr() && is(T::kLBracket)) {
        const Token br = cur();
        DepthGuard dg(*this);
        if (!dg.ok) return err_node(at);
        advance();
        const uint32_t i = expr();
        if (!expect(T::kRBracket, "expected ']'")) return err_node(at);
        n = index(n, i, br);
    }
    if (ty(n).arr() && is(T::kDot)) return n; // length()
    if (erroneous(n)) return n;
    if (ty(n).arr() || !is(T::kLParen)) return error(at, "subroutine uniforms can only be called"), err_node(at);
    DepthGuard dg(*this);
    if (!dg.ok) return err_node(at);
    advance();
    Vec<uint32_t> args;
    args.push(n);
    call_args(args);
    if (dead) return err_node(at);
    for (uint32_t a : args)
        if (erroneous(a)) return err_node(at);
    return user_call(sh.fns[sh.syms[sid].sub].name, args, at);
}

// Whether an image may be used by a built-in function
bool Parser::check_image(In in, uint32_t arg) {
    const uint8_t f = mem_flags(arg);
    const Symbol* s = root(arg);
    const char* why = nullptr;
    if (in != In::kImageStore && !is_image_query(in) && (f & kMemWriteOnly)) why = "image is writeonly";
    else if (in != In::kImageLoad && !is_image_query(in) && (f & kMemReadOnly)) why = "image is readonly";
    else if (is_image_atomic(in) && s && s->format && s->format != 0x8235 && s->format != 0x8236 && // GL_R32I, GL_R32UI, GL_R32F
             !(in == In::kImageExchange && s->format == 0x822E))
        why = "atomic operations require an image of format r32i or r32ui";
    if (why) error_n(arg, why);
    return !why;
}

// Offsets and component of a gather: constant expressions, but GL_ARB_gpu_shader5 lifts this for a single offset
bool Parser::check_gather(In in, const Vec<uint32_t>& args) {
    uint32_t k = 2u + samp_shape(ty(args[0]).samp).shadow;
    if (in != In::kTexGather) {
        if (!is_const(args[k]) && (in == In::kTexGatherOffsets || !ext[kExtGpuShader5])) return error_n(args[k], "texel offset must be a constant expression"), false;
        ++k;
    }
    if (k == args.size() || (is_const(args[k]) && cval(args[k]) < 4)) return true;
    return error_n(args[k], "the component of a gather must be a constant expression of 0 to 3"), false;
}

// Arguments of interpolation functions and of those for vertex streams
bool Parser::check_stage_fn(In in, const Vec<uint32_t>& args) {
    if (is_interpolate(in)) {
        uint32_t n = args[0];
        while (sh.nodes[n].kind == NK::kField || (sh.nodes[n].kind == NK::kIndex && !ty(sh.nodes[n].a).vector())) n = sh.nodes[n].a;
        if (sh.nodes[n].kind == NK::kVar && sh.syms[sh.nodes[n].a].qual == Qual::kVarying) return true;
        return error_n(args[0], "interpolation functions require a shader input or an element of one"), false;
    }
    if (in != In::kEmitStreamVertex && in != In::kEndStreamPrimitive) return true;
    if (!is_const(args[0])) return error_n(args[0], "the vertex stream must be a constant expression"), false;
    if (cval(args[0])) sh.flags |= cval(args[0]) < sh.opt.max_vertex_streams ? kShStreams : kShBadStream;
    return true;
}

uint32_t Parser::call(uint32_t name, Vec<uint32_t>& args, const Token& at) {
    for (uint32_t a : args)
        if (erroneous(a)) return err_node(at);
    for (const Function& f : sh.fns)
        if (f.name == name && (f.flags & kFnVisible)) return user_call(name, args, at);
    const char* nm = sh.names.str(name);
    constexpr size_t kMaxArgs = sizeof(BuiltinMatch::params) / sizeof(Type);
    Type at_[kMaxArgs];
    if (args.size() <= kMaxArgs)
        for (size_t i = 0; i < args.size(); ++i) at_[i] = ty(args[i]);
    BuiltinMatch bm;
    const char* msg = nullptr;
    const int r = args.size() <= kMaxArgs ? resolve_builtin(sh, nm, at_, static_cast<uint32_t>(args.size()), allow_conv(),
                                                     ext.data(), bm, &msg)
                                   : (is_builtin_fn(sh, nm) ? -1 : 0);
    if (r == 1) {
        for (uint32_t i = 0; i < bm.n; ++i)
            if (bm.conv_mask & (1u << i)) args[i] = conv(args[i], bm.params[i]);
        for (uint32_t i = out_args(bm.in); i < bm.n; ++i) {
            if (!lvalue(args[i], true, "out parameter")) return err_node(at);
            unread.push(args[i]);
        }
        if ((is_gather(bm.in) && !check_gather(bm.in, args)) || !check_stage_fn(bm.in, args)) return err_node(at);
        if (is_mem_atomic(bm.in)) {
            const Symbol* s = root(args[0]);
            if (!s || (s->qual != Qual::kBuffer && s->qual != Qual::kShared)) {
                error_n(args[0], "atomic operation requires a buffer or shared variable");
                return err_node(at);
            }
            if (!lvalue(args[0], true, "atomic operation")) return err_node(at);
            unread.push(args[0]);
        }
        if (bm.in == In::kBarrier && sh.stage == Stage::kTessCtrl) {
            const bool in_main = cur_fn != kNone && str_eq(sh.names.str(sh.fns[cur_fn].name), "main");
            if (!in_main || loops || switches || ifs || saw_return) {
                error(at, "barrier() of a control shader must be in main(), outside of control flow and before any return");
                return err_node(at);
            }
        }
        if (is_image(bm.in) && !check_image(bm.in, args[0])) return err_node(at);
        if (is_image_query(bm.in)) sh.flags |= kShImageSize;
        if (bm.in == In::kTexSamples) sh.flags |= kShTexSamples;
        if (const uint32_t o = args.empty() ? 0 : tex_offset_arg(bm.in, sh.nodes[args[0]].type.samp); o && !is_const(args[o])) {
            error_n(args[o], "texel offset must be a constant expression");
            return err_node(at);
        } else if (o && bm.in < In::kTexelFetch) {
            sh.flags |= kShTexOffset;
        }
        const uint32_t n = node(NK::kIntrin, bm.ret, at, kNone, list(args), bm.n, kNone, static_cast<uint8_t>(bm.in));
        // Built-in calls are constant expressions from GLSL 1.20 and ES 1.00 on (section 5.10)
        bool all_const = intrin_const_foldable(bm.in) && (sh.es || sh.version >= 120 || builtin);
        for (uint32_t a : args) all_const = all_const && is_const(a);
        if (all_const) return fold(n);
        // pow(x, 0) and pow(1, y) are 1 (pow is undefined where this differs); folding lets constant
        // conditions remove dead calls as other compilers do
        if (bm.in == In::kPow && ((const_all(args[1], 0.0f) && pure_expr(sh, args[0])) ||
                                  (const_all(args[0], 1.0f) && pure_expr(sh, args[1])))) {
            const uint32_t off = static_cast<uint32_t>(sh.consts.size());
            for (uint32_t i = 0; i < bm.ret.rows; ++i) sh.consts.push(f2u(1.0f));
            return node(NK::kConst, bm.ret, at, off);
        }
        return n;
    }
    Str m;
    if (r == 0) m << "undeclared function '" << nm << "'";
    else if (r == -2) m << "ambiguous call to built-in function '" << nm << "'";
    else if (r == -3) m << "built-in function '" << nm << "' " << (msg ? msg : "is not available");
    else m << "no matching overload for call to built-in function '" << nm << "'";
    error(at, m.c_str());
    return err_node(at);
}

// ---- Expressions ----

uint32_t Parser::expr() {
    uint32_t l = assignment();
    while (is(T::kComma) && !dead) {
        const Token at = cur();
        advance();
        const uint32_t r = assignment();
        if (erroneous(l) || erroneous(r)) l = err_node(at);
        // Desktop GLSL folds a sequence of constants to its last operand (as other compilers); ES 1.00 does not
        else if (!sh.es && !sh.es3 && is_const(l) && is_const(r)) l = r, ++seq_folds;
        else l = node(NK::kComma, ty(r), at, l, r);
    }
    return l;
}

uint32_t Parser::assignment() {
    const uint32_t l = conditional();
    Bop op;
    switch (cur().kind) {
    case T::kAssign: op = kAssignOp; break;
    case T::kAddAssign: op = kAdd; break;
    case T::kSubAssign: op = kSub; break;
    case T::kMulAssign: op = kMul; break;
    case T::kDivAssign: op = kDiv; break;
    case T::kModAssign: op = kMod; break;
    case T::kShlAssign: op = kShl; break;
    case T::kShrAssign: op = kShr; break;
    case T::kAndAssign: op = kBitAnd; break;
    case T::kOrAssign: op = kBitOr; break;
    case T::kXorAssign: op = kBitXor; break;
    default: return l;
    }
    const Token at = cur();
    advance();
    DepthGuard dg(*this);
    if (!dg.ok) return err_node(at);
    const uint32_t r = assignment();
    return assign(op, l, r, at);
}

uint32_t Parser::conditional() {
    const uint32_t c = binop(1);
    if (!is(T::kQuestion) || dead) return c;
    const Token at = cur();
    advance();
    DepthGuard dg(*this);
    if (!dg.ok) return err_node(at);
    const uint32_t a = expr();
    if (!expect(T::kColon, "expected ':' in conditional expression")) return err_node(at);
    const uint32_t b = assignment();
    return ternary(c, a, b, at);
}

int bin_prec(T k) {
    switch (k) {
    case T::kOrOr: return 1;
    case T::kXorXor: return 2;
    case T::kAndAnd: return 3;
    case T::kPipe: return 4;
    case T::kCaret: return 5;
    case T::kAmp: return 6;
    case T::kEqEq: case T::kNe: return 7;
    case T::kLt: case T::kGt: case T::kLe: case T::kGe: return 8;
    case T::kShl: case T::kShr: return 9;
    case T::kPlus: case T::kMinus: return 10;
    case T::kStar: case T::kSlash: case T::kPercent: return 11;
    default: return 0;
    }
}

uint32_t Parser::binop(int min) {
    uint32_t l = unary_expr();
    for (;;) {
        const T k = cur().kind;
        const int pr = bin_prec(k);
        if (!pr || pr < min || dead) return l;
        const Token at = cur();
        advance();
        const uint32_t r = binop(pr + 1);
        switch (k) {
        case T::kOrOr: case T::kAndAnd: l = logical(k, l, r, at); break;
        case T::kXorXor: l = binary(kXor, l, r, at); break;
        case T::kEqEq: l = binary(kEq, l, r, at); break;
        case T::kNe: l = binary(kNe, l, r, at); break;
        case T::kLt: l = binary(kLt, l, r, at); break;
        case T::kGt: l = binary(kGt, l, r, at); break;
        case T::kLe: l = binary(kLe, l, r, at); break;
        case T::kGe: l = binary(kGe, l, r, at); break;
        case T::kPlus: l = binary(kAdd, l, r, at); break;
        case T::kMinus: l = binary(kSub, l, r, at); break;
        case T::kStar: l = binary(kMul, l, r, at); break;
        case T::kSlash: l = binary(kDiv, l, r, at); break;
        case T::kPercent: l = binary(kMod, l, r, at); break;
        case T::kShl: l = binary(kShl, l, r, at); break;
        case T::kShr: l = binary(kShr, l, r, at); break;
        case T::kAmp: l = binary(kBitAnd, l, r, at); break;
        case T::kPipe: l = binary(kBitOr, l, r, at); break;
        default: l = binary(kBitXor, l, r, at); break;
        }
    }
}

uint32_t Parser::unary_expr() {
    const Token at = cur();
    switch (at.kind) {
    case T::kInc:
    case T::kDec:
    case T::kMinus:
    case T::kBang:
    case T::kPlus:
    case T::kTilde: {
        DepthGuard dg(*this);
        if (!dg.ok) return err_node(at);
        advance();
        if (at.kind == T::kInc) return unary(kPreInc, unary_expr(), at);
        if (at.kind == T::kDec) return unary(kPreDec, unary_expr(), at);
        if (at.kind == T::kMinus) return unary(kNeg, unary_expr(), at);
        if (at.kind == T::kBang) return unary(kNot, unary_expr(), at);
        if (at.kind == T::kPlus) {
            const uint32_t a = unary_expr();
            if (!erroneous(a) && (!ty(a).numeric() || ty(a).arr())) {
                type_error(a, "unary '+' on", ty(a));
                return err_node(at);
            }
            return a;
        }
        return unary(kBitNot, unary_expr(), at);
    }
    default: return postfix();
    }
}

void Parser::call_args(Vec<uint32_t>& args) {
    if (accept(T::kRParen)) return;
    if (is(T::kVoid) && la(1).kind == T::kRParen) {
        advance(), advance();
        return;
    }
    for (;;) {
        args.push(assignment());
        if (accept(T::kComma)) continue;
        expect(T::kRParen, "expected ')' after arguments");
        return;
    }
}

uint32_t Parser::postfix() {
    uint32_t n = primary();
    for (;;) {
        if (dead) return n;
        const Token at = cur();
        if (accept(T::kLBracket)) {
            DepthGuard dg(*this);
            if (!dg.ok) return err_node(at);
            const uint32_t i = expr();
            if (!expect(T::kRBracket, "expected ']'")) return err_node(at);
            n = index(n, i, at);
        } else if (accept(T::kDot)) {
            const Token nm = cur();
            if (!expect(T::kIdent, "expected field name after '.'")) return err_node(at);
            if (str_eq(sh.names.str(nm.val), "length") && is(T::kLParen) && !erroneous(n) && (ty(n).arr() || (relaxed() && (ty(n).vector() || ty(n).matrix())))) {
                advance();
                expect(T::kRParen, "expected ')' after length(");
                if (!ty(n).arr()) {
                    const uint32_t v = ty(n).matrix() ? ty(n).cols : ty(n).rows;
                    n = cnode(mk(Base::kInt), &v, 1, at);
                    continue;
                }
                if (sh.es || sh.version < 120) error(nm, "array length() requires GLSL 1.20");
                unread.push(n);
                if (ty(n).length() < 0 && ext[kExtSsbo]) { // known at run time, or to the linker
                    Vec<uint32_t> a;
                    a.push(n);
                    sh.flags |= kShBufLength;
                    if (Member* m = unsized_member(n)) m->dyn_index = true;
                    n = node(NK::kIntrin, mk(Base::kInt), at, kNone, list(a), 1, kNone, static_cast<uint8_t>(In::kBufLen));
                    continue;
                }
                if (ty(n).length() < 0) {
                    error(nm, "length() of an implicitly sized array");
                    n = err_node(at);
                    continue;
                }
                const uint32_t v = static_cast<uint32_t>(ty(n).length());
                n = cnode(mk(Base::kInt), &v, 1, at);
                continue;
            }
            n = field(n, nm);
        } else if (accept(T::kInc)) {
            n = unary(kPostInc, n, at);
        } else if (accept(T::kDec)) {
            n = unary(kPostDec, n, at);
        } else {
            return n;
        }
    }
}

uint32_t Parser::primary() {
    const Token t = cur();
    switch (t.kind) {
    case T::kIntLit: advance(); return cnode(mk(Base::kInt), &t.val, 1, t);
    case T::kUintLit: advance(); return cnode(mk(Base::kUint), &t.val, 1, t);
    case T::kFloatLit: advance(); return cnode(mk(Base::kFloat), &t.val, 1, t);
    case T::kTrue:
    case T::kFalse: {
        advance();
        const uint32_t v = t.kind == T::kTrue ? 0xffffffffu : 0;
        return cnode(mk(Base::kBool), &v, 1, t);
    }
    case T::kLParen: {
        DepthGuard dg(*this);
        if (!dg.ok) return err_node(t);
        advance();
        const uint32_t e = expr();
        expect(T::kRParen, "expected ')'");
        return e;
    }
    case T::kTypeName:
    case T::kStruct:
    case T::kLowp:
    case T::kMediump:
    case T::kHighp: {
        DepthGuard dg(*this);
        if (!dg.ok) return err_node(t);
        uint8_t prec = 0;
        const Type ct = parse_type(prec);
        if (!expect(T::kLParen, "expected '(' after type name in constructor")) return err_node(t);
        Vec<uint32_t> args;
        call_args(args);
        return ctor(ct, args, t);
    }
    case T::kIdent: {
        const Ent* e = lookup(t.val);
        if (e && e->kind == kEntStruct) {
            DepthGuard dg(*this);
            if (!dg.ok) return err_node(t);
            uint8_t prec = 0;
            const Type ct = parse_type(prec);
            if (!expect(T::kLParen, "expected '(' after structure name in constructor")) return err_node(t);
            Vec<uint32_t> args;
            call_args(args);
            return ctor(ct, args, t);
        }
        advance();
        if (e && e->kind == kEntVar && sh.syms[e->id].sub != kNone) return sub_call(e->id, t);
        if (is(T::kLParen) && (!e || e->kind == kEntFn || fn_namespace())) {
            DepthGuard dg(*this);
            if (!dg.ok) return err_node(t);
            advance();
            Vec<uint32_t> args;
            call_args(args);
            if (dead) return err_node(t);
            return call(t.val, args, t);
        }
        if (e && e->kind == kEntIoBlock) {
            return node(NK::kIoBlock, sh.io_blocks[e->id].arr, t, e->id);
        }
        if (!e || e->kind != kEntVar) {
            Str m;
            m << (e && e->kind == kEntSubType ? "subroutine type '" : e ? "function '" : "undeclared identifier '") << sh.names.str(t.val) << (e ? "' used as a variable" : "'");
            error(t, m.c_str());
            return err_node(t);
        }
        if (sh.syms[e->id].bi == Bi::kInstanceId && !ext[kExtInstanced] && !ext[kExtGpuShader4]) {
            error(t, "gl_InstanceID requires '#extension GL_ARB_draw_instanced' or 'GL_EXT_draw_instanced'");
            return err_node(t);
        }
        if (sh.syms[e->id].bi == Bi::kDrawParam && !ext[kExtDrawParams] && str_ends(sh.names.str(t.val), "ARB")) {
            error(t, "draw parameters require '#extension GL_ARB_shader_draw_parameters'");
            return err_node(t);
        }
        if (const Bi b = sh.syms[e->id].bi; !ext[kExtSampleShading] && ((b >= Bi::kSampleId && b <= Bi::kSampleMask) ||
                                                                         (b == Bi::kState && str_eq(sh.names.str(t.val), "gl_NumSamples")))) {
            Str m;
            m << sh.names.str(t.val) << " requires '#extension GL_ARB_sample_shading'";
            error(t, m.c_str());
            return err_node(t);
        }
        if (const char* x = view_ext(sh.syms[e->id])) {
            need_ext(t, sh.syms[e->id], x);
            return err_node(t);
        }
        return sym_ref(e->id, t);
    }
    default:
        syntax("expected expression");
        return err_node(t);
    }
}

int32_t Parser::const_int(const char* what) {
    const Token at = cur();
    const uint32_t seq = seq_folds;
    const uint32_t n = conditional();
    if (erroneous(n)) return kBadInt;
    // GLSL 1.20 resolves "float a[2, 3]" by making a sequence non-constant for array sizes (as Mesa)
    if (seq != seq_folds && sh.version >= 120) {
        Str m;
        m << what << " cannot use the sequence operator";
        error(at, m.c_str());
        return kBadInt;
    }
    if (!is_const(n) || !ty(n).integer() || !ty(n).scalar()) {
        Str m;
        m << what << " must be a constant integer expression";
        error(at, m.c_str());
        return kBadInt;
    }
    return static_cast<int32_t>(cval(n));
}

// ---- Types and declarations ----

bool Parser::type_start(size_t k) const {
    const Token& t = la(k);
    if (t.kind == T::kTypeName || t.kind == T::kVoid || t.kind == T::kStruct || t.kind == T::kLowp ||
        t.kind == T::kMediump || t.kind == T::kHighp)
        return true;
    if (t.kind != T::kIdent) return false;
    const Ent* e = lookup(t.val);
    return e && e->kind == kEntStruct;
}

static uint8_t mem_qual(T k) {
    switch (k) {
    case T::kCoherent: return kMemCoherent;
    case T::kVolatile: return kMemVolatile;
    case T::kRestrict: return kMemRestrict;
    case T::kReadOnly: return kMemReadOnly;
    case T::kWriteOnly: return kMemWriteOnly;
    default: return 0;
    }
}

// Format layout qualifiers of images with their GL enums
struct ImageFormat {
    const char* name;
    uint16_t gl;
    Base base;
};
static constexpr ImageFormat kImageFormats[] = {
    {"rgba32f", 0x8814, Base::kFloat}, {"rgba16f", 0x881A, Base::kFloat}, {"rg32f", 0x8230, Base::kFloat}, {"rg16f", 0x822F, Base::kFloat},
    {"r11f_g11f_b10f", 0x8C3A, Base::kFloat}, {"r32f", 0x822E, Base::kFloat}, {"r16f", 0x822D, Base::kFloat}, {"rgba16", 0x805B, Base::kFloat},
    {"rgb10_a2", 0x8059, Base::kFloat}, {"rgba8", 0x8058, Base::kFloat}, {"rg16", 0x822C, Base::kFloat}, {"rg8", 0x822B, Base::kFloat},
    {"r16", 0x822A, Base::kFloat}, {"r8", 0x8229, Base::kFloat}, {"rgba16_snorm", 0x8F9B, Base::kFloat}, {"rgba8_snorm", 0x8F97, Base::kFloat},
    {"rg16_snorm", 0x8F99, Base::kFloat}, {"rg8_snorm", 0x8F95, Base::kFloat}, {"r16_snorm", 0x8F98, Base::kFloat}, {"r8_snorm", 0x8F94, Base::kFloat},
    {"rgba32i", 0x8D82, Base::kInt}, {"rgba16i", 0x8D88, Base::kInt}, {"rgba8i", 0x8D8E, Base::kInt}, {"rg32i", 0x823B, Base::kInt},
    {"rg16i", 0x8239, Base::kInt}, {"rg8i", 0x8237, Base::kInt}, {"r32i", 0x8235, Base::kInt}, {"r16i", 0x8233, Base::kInt}, {"r8i", 0x8231, Base::kInt},
    {"rgba32ui", 0x8D70, Base::kUint}, {"rgba16ui", 0x8D76, Base::kUint}, {"rgb10_a2ui", 0x906F, Base::kUint}, {"rgba8ui", 0x8D7C, Base::kUint},
    {"rg32ui", 0x823C, Base::kUint}, {"rg16ui", 0x823A, Base::kUint}, {"rg8ui", 0x8238, Base::kUint}, {"r32ui", 0x8236, Base::kUint},
    {"r16ui", 0x8234, Base::kUint}, {"r8ui", 0x8232, Base::kUint},
};

bool Parser::qual_start() const {
    switch (cur().kind) {
    case T::kConst: case T::kAttribute: case T::kUniform: case T::kVarying: case T::kCentroid: case T::kInvariant:
    case T::kFlat: case T::kSmooth: case T::kNoPerspective: case T::kIn: case T::kOut: case T::kInout: case T::kLayout:
    case T::kBuffer: case T::kShared: case T::kPatch: case T::kSample: case T::kPrecise:
        return true;
    default: return mem_qual(cur().kind) != 0;
    }
}

// The formats of GLSL ES 3.10 section 4.4.7: rgba32f, rgba16f, r32f, rgba8, rgba8_snorm and the integer ones of the same sizes
static bool es3_format(uint16_t gl) {
    constexpr uint16_t kGl[] = {0x8814, 0x881A, 0x822E, 0x8058, 0x8F97, 0x8D82, 0x8D88, 0x8D8E, 0x8235, 0x8D70, 0x8D76, 0x8D7C, 0x8236};
    for (uint16_t f : kGl)
        if (f == gl) return true;
    return false;
}

// Layout qualifier names are not case sensitive, but in GLSL ES
static bool layout_name(const char* s, const char* name) {
    for (; *s && *name; ++s, ++name)
        if ((*s >= 'A' && *s <= 'Z' ? *s + 32 : *s) != *name) return false;
    return *s == *name;
}

// Primitive names of geometry shader layouts; bit 0 of use: in, bit 1: out
struct GsLayout {
    const char* name;
    GsPrim prim;
    uint8_t use;
};
static constexpr GsLayout kGsLayouts[] = {
    {"points", GsPrim::kPoints, 3}, {"lines", GsPrim::kLines, 1}, {"lines_adjacency", GsPrim::kLinesAdj, 1},
    {"triangles", GsPrim::kTriangles, 1}, {"triangles_adjacency", GsPrim::kTrianglesAdj, 1},
    {"line_strip", GsPrim::kLines, 2}, {"triangle_strip", GsPrim::kTriangles, 2},
};

// Layouts of evaluation shader inputs; group: those of which one applies
struct TessLayout {
    const char* name;
    uint8_t group, value;
};
static constexpr TessLayout kTessLayouts[] = {
    {"triangles", kTessDomain, static_cast<uint8_t>(Domain::kTriangles)}, {"quads", kTessDomain, static_cast<uint8_t>(Domain::kQuads)},
    {"isolines", kTessDomain, static_cast<uint8_t>(Domain::kIsolines)}, {"equal_spacing", kTessSpacing, static_cast<uint8_t>(Spacing::kEqual)},
    {"fractional_odd_spacing", kTessSpacing, static_cast<uint8_t>(Spacing::kFractionalOdd)},
    {"fractional_even_spacing", kTessSpacing, static_cast<uint8_t>(Spacing::kFractionalEven)},
    {"cw", kTessWinding, 0}, {"ccw", kTessWinding, 1}, {"point_mode", 0, 0},
};

enum : uint8_t { kInUniform = 1, kInIo = 2 }; // layout qualifiers of a uniform or interface block member

// Layout qualifiers with a value, and the extensions that bring them
struct LayoutValue {
    const char* name;
    uint32_t Quals::*at;
    uint32_t ext[4];
    uint8_t member; // also for members of a block: kInUniform, kInIo
};
static constexpr LayoutValue kLayoutValues[] = {
    {"location", &Quals::loc, {kExtExplicitAttribLoc, kExtUniformLoc, kExtSeparate, kExtSeparate}, kInIo},
    {"index", &Quals::index, {kExtExplicitAttribLoc, kExtUniformLoc, kExtUniformLoc, kExtUniformLoc}, 0},
    {"binding", &Quals::binding, {kExt420Pack, kExtSsbo, kExtCounters, kExtImages}, 0},
    {"component", &Quals::component, {kExtEnhanced, kExtEnhanced, kExtEnhanced, kExtEnhanced}, kInIo},
    {"offset", &Quals::offset, {kExtEnhanced, kExtEnhanced, kExtEnhanced, kExtEnhanced}, kInUniform},
    {"offset", &Quals::offset, {kExtCounters, kExtCounters, kExtCounters, kExtCounters}, 0},
    {"align", &Quals::align, {kExtEnhanced, kExtEnhanced, kExtEnhanced, kExtEnhanced}, kInUniform},
    {"xfb_buffer", &Quals::xfb_buffer, {kExtEnhanced, kExtEnhanced, kExtEnhanced, kExtEnhanced}, kInIo},
    {"xfb_offset", &Quals::xfb_offset, {kExtEnhanced, kExtEnhanced, kExtEnhanced, kExtEnhanced}, kInIo},
    {"xfb_stride", &Quals::xfb_stride, {kExtEnhanced, kExtEnhanced, kExtEnhanced, kExtEnhanced}, kInIo},
    {"local_size_x", &Quals::size_x, {kExtCompute, kExtCompute, kExtCompute, kExtCompute}, 0},
    {"local_size_y", &Quals::size_y, {kExtCompute, kExtCompute, kExtCompute, kExtCompute}, 0},
    {"local_size_z", &Quals::size_z, {kExtCompute, kExtCompute, kExtCompute, kExtCompute}, 0},
};

// layout(...): records the qualifiers, check_layout() tells whether they fit the declaration. member: kInUniform or kInIo
bool Parser::parse_layout(Quals& q, uint8_t member) {
    if (!q.layout) q.at = cur();
    q.layout = true;
    advance();
    if (!expect(T::kLParen, "expected '(' after 'layout'")) return false;
    uint32_t seen = 0; // values given in this pair of parentheses
    do {
        const Token id = cur();
        if (!is(T::kReserved) && !is(T::kIdent) && !is(T::kShared)) return expect(T::kIdent, "expected layout qualifier name");
        advance();
        const char* nm = sh.names.str(id.val);
        auto named = [&](const char* name) { return sh.es3 ? str_eq(nm, name) : layout_name(nm, name); };
        if ((ext[kExtUbo] || ext[kExtSsbo]) && member != kInIo) {
            constexpr const char* kPack[] = {"shared", "packed", "std140", "std430"};
            constexpr const char* kMajor[] = {"column_major", "row_major"};
            bool known = false;
            for (uint8_t k = 0; k < (ext[kExtSsbo] ? 4 : 3); ++k)
                if (named(kPack[k])) {
                    q.packing = static_cast<Packing>(k + 1), known = true;
                    if (member) error(id, "block packing qualifiers are not allowed on block members");
                }
            for (uint8_t k = 0; k < 2; ++k)
                if (named(kMajor[k])) q.major = static_cast<uint8_t>(k + 1), known = true;
            if (known) continue;
        }
        if (ext[kExtFragCoord] && !member) {
            const uint8_t c = named("origin_upper_left") ? 1 : named("pixel_center_integer") ? 2 : 0;
            q.coord |= c;
            if (c) continue;
        }
        if ((ext[kExtConsDepth] || ext[kExtAmdConsDepth]) && sh.stage == Stage::kFragment && !member) {
            constexpr const char* kDepth[] = {"depth_any", "depth_greater", "depth_less", "depth_unchanged"};
            bool known = false;
            for (uint8_t k = 0; k < 4; ++k)
                if (named(kDepth[k])) q.depth = static_cast<uint8_t>(k + 1), known = true;
            if (known) continue;
        }
        if (ext[kExtImages] && !member) {
            uint8_t f = 0;
            for (uint8_t k = 0; k < sizeof(kImageFormats) / sizeof(kImageFormats[0]); ++k)
                if (named(kImageFormats[k].name) && (!sh.es3 || es3_format(kImageFormats[k].gl))) f = static_cast<uint8_t>(k + 1);
            const bool early = sh.stage == Stage::kFragment && named("early_fragment_tests");
            q.early |= early;
            if (f) q.format = f;
            if (f || early) continue;
        }
        const bool gs = sh.stage == Stage::kGeometry && sh.v150() && !member;
        if (gs) {
            uint8_t bit = 0;
            for (uint32_t k = 0; k < sizeof(kGsLayouts) / sizeof(kGsLayouts[0]); ++k)
                if (named(kGsLayouts[k].name)) bit = static_cast<uint8_t>(1u << k);
            if (bit && q.prims) {
                error(id, "more than one primitive type in a layout qualifier");
                return false;
            }
            q.prims |= bit;
            if (bit) continue;
        }
        if (sh.stage == Stage::kTessEval && !member) {
            uint16_t bit = 0;
            for (uint32_t k = 0; k < sizeof(kTessLayouts) / sizeof(kTessLayouts[0]); ++k)
                if (named(kTessLayouts[k].name)) bit = static_cast<uint16_t>(1u << k);
            q.tess |= bit;
            if (bit) continue;
        }
        uint32_t Quals::*at = gs && named("max_vertices") ? &Quals::max_vertices : nullptr;
        if (sh.stage == Stage::kTessCtrl && !member && named("vertices")) at = &Quals::vertices;
        uint32_t bit = at ? 1u << 31 : 0;
        if (sh.stage == Stage::kGeometry && ext[kExtGpuShader5] && member != kInUniform) {
            if (named("stream")) at = &Quals::stream, bit = 1u << 30;
            if (!member && named("invocations")) at = &Quals::invocations, bit = 1u << 29;
        }
        for (uint32_t k = 0; k < sizeof(kLayoutValues) / sizeof(kLayoutValues[0]); ++k) {
            const LayoutValue& v = kLayoutValues[k];
            if (str_eq(nm, v.name) && (!sh.es3 || v.at != &Quals::index) && (!member || (v.member & member)) && (ext[v.ext[0]] || ext[v.ext[1]] || ext[v.ext[2]] || ext[v.ext[3]])) at = v.at, bit = 1u << k;
        }
        if (!at) {
            Str m;
            m << "unknown layout qualifier '" << nm << "'";
            error(id, m.c_str());
            return false;
        }
        if ((seen & bit) && !ext[kExtEnhanced] && at != &Quals::binding && at != &Quals::offset) { // the last of these counts
            error(id, "layout qualifier given twice");
            return false;
        }
        seen |= bit;
        if (!expect(T::kAssign, "expected '=' after layout qualifier") || !layout_value(q.*at)) return false;
    } while (accept(T::kComma));
    return expect(T::kRParen, "expected ')' after layout qualifiers");
}

// An integer literal, or any constant expression with GL_ARB_enhanced_layouts
bool Parser::layout_value(uint32_t& out) {
    const Token v = cur();
    if (ext[kExtEnhanced]) {
        const int32_t n = const_int("layout qualifier value");
        if (n < 0 && n != kBadInt) error(v, "layout qualifier value must not be negative");
        out = n < 0 ? 0 : static_cast<uint32_t>(n);
        return n >= 0;
    }
    if ((v.kind != T::kIntLit && v.kind != T::kUintLit) || v.val > 0x7fffffffu || (la(1).kind != T::kComma && la(1).kind != T::kRParen)) {
        error(v, "layout qualifier value must be a non-negative integer literal");
        return false;
    }
    advance();
    out = v.val;
    return true;
}

// Whether the layout qualifiers of a global declaration fit its other qualifiers
bool Parser::check_layout(const Quals& q) {
    if (!q.layout) return true;
    const Token& at = q.at;
    auto bad = [&](const char* m) {
        error(at, m);
        return false;
    };
    const bool blk = q.packing != Packing::kNone || q.major, fs = sh.stage == Stage::kFragment, buf = q.q == Qual::kBuffer;
    const bool uni = q.q == Qual::kUniform || buf, size = q.size_x != kNone || q.size_y != kNone || q.size_z != kNone;
    if (size && (q.q != Qual::kIn || sh.stage != Stage::kCompute || !is(T::kSemi))) return bad("the local size only applies to 'in' alone in compute shaders");
    if (q.early && (q.q != Qual::kVarying || !q.io || !is(T::kSemi))) return bad("layout(early_fragment_tests) only applies to 'in' alone");
    if (q.format && (!uni || buf)) return bad("format layout qualifiers only apply to image uniforms");
    if (q.packing == Packing::kStd430 && !buf) return bad("layout(std430) only applies to shader storage blocks");
    if (buf && q.loc != kNone) return bad("layout(location) does not apply to shader storage blocks");
    const bool xfb = q.xfb_buffer != kNone || q.xfb_offset != kNone || q.xfb_stride != kNone;
    const bool out = q.io && (q.q == Qual::kFragOut || (q.q == Qual::kVarying && !fs));
    if (q.tess && (q.q != Qual::kVertIn || blk || q.loc != kNone || !is(T::kSemi))) return bad("tessellation layout qualifiers only apply to 'in' alone");
    if (q.vertices != kNone && (q.q != Qual::kVertOut || blk || q.loc != kNone || !is(T::kSemi)))
        return bad("layout(vertices) only applies to 'out' alone");
    if (q.stream != kNone && !(out && sh.stage == Stage::kGeometry)) return bad("layout(stream) only applies to geometry shader outputs");
    if (q.stream != kNone && q.stream >= sh.opt.max_vertex_streams) return bad("layout(stream) exceeds GL_MAX_VERTEX_STREAMS");
    if ((q.prims || q.max_vertices != kNone || q.invocations != kNone) && (blk || q.loc != kNone || q.index != kNone || !q.io || !is(T::kSemi)))
        return bad("geometry shader layout qualifiers only apply to 'in' or 'out' alone");
    if (q.coord && (!(q.q == Qual::kVarying && fs) || blk || q.loc != kNone || q.index != kNone))
        return bad("fragment coordinate layout qualifiers only apply to 'in vec4 gl_FragCoord'");
    if (q.depth && !(q.io && q.q == Qual::kFragOut)) return bad("depth layout qualifiers only apply to 'out float gl_FragDepth'");
    if (blk && (!uni || q.loc != kNone || q.index != kNone)) return bad("uniform block layout qualifiers must be followed by 'uniform'");
    if (q.binding != kNone && !uni) return bad("layout(binding) only applies to samplers, images, atomic counters and blocks");
    if ((q.offset != kNone || q.align != kNone) && !uni) return bad("layout(offset) and layout(align) only apply to uniform blocks and their members");
    if (q.align != kNone && (!q.align || q.align & (q.align - 1))) return bad("layout(align) must be a power of two");
    if (q.xfb_offset != kNone && q.xfb_offset % 4) return bad("layout(xfb_offset) must be a multiple of 4");
    if (xfb && (!out || fs)) return bad("transform feedback layout qualifiers only apply to outputs of vertex processing stages");
    if (q.sub && !uni) {
        if (q.loc != kNone || q.component != kNone) return bad("layout(location) does not apply to subroutines");
        if (q.index != kNone && !ext[kExtUniformLoc]) return bad("the layout(index) of subroutines requires '#extension GL_ARB_explicit_uniform_location'");
        return q.index == kNone || q.index < sh.opt.max_subroutines || bad("layout(index) exceeds GL_MAX_SUBROUTINES");
    }
    if (q.component != kNone && q.loc == kNone) return bad("layout(component) requires a location");
    if (q.component != kNone && q.component > 3) return bad("layout(component) must be 0 to 3");
    if (q.index != kNone && q.loc == kNone) return bad("layout(index) requires a location");
    if (q.index != kNone && q.index > 1) return bad("layout(index) must be 0 or 1");
    if (q.loc == kNone) return true;
    if (uni) {
        if (!ext[kExtUniformLoc]) return bad("layout qualifiers must be followed by 'in' or 'out'");
        if (q.index != kNone) return bad("layout(index) only applies to fragment shader outputs");
        if (q.sub) return q.loc < sh.opt.max_subroutine_locations || bad("location exceeds GL_MAX_SUBROUTINE_UNIFORM_LOCATIONS");
        return q.loc < sh.opt.max_uniform_locations || bad("uniform location exceeds GL_MAX_UNIFORM_LOCATIONS");
    }
    if (!q.io) return bad("layout qualifiers must be followed by 'in' or 'out'");
    if (q.q != Qual::kAttribute && q.q != Qual::kFragOut && !ext[kExtSeparate])
        return bad("layout(location) only applies to vertex shader inputs and fragment shader outputs");
    if (q.q != Qual::kFragOut && q.index != kNone) return bad("layout(index) only applies to fragment shader outputs");
    return true;
}

// Qualifiers of a declaration; before GLSL 4.20 they come as layout, precise, invariant, interpolation and centroid, storage
bool Parser::parse_quals(Quals& q) {
    const bool fs = sh.stage == Stage::kFragment;
    Token st = cur(); // the storage qualifier
    for (uint32_t last = 0;; advance()) {
        const Token t = cur();
        if (const uint8_t m = mem_qual(t.kind)) { // in any order
            q.mem |= m;
            continue;
        }
        if (is(T::kSubroutine)) {
            if (q.sub) return error(t, "duplicate 'subroutine' qualifier"), false;
            q.sub = true;
            if (la(1).kind == T::kLParen && !subroutine_types(q)) return false;
            continue;
        }
        const uint16_t interp = is(T::kFlat) ? kSymFlat : is(T::kSmooth) ? kSymSmooth : is(T::kNoPerspective) ? kSymNoPersp : 0;
        // GL_EXT_gpu_shader4 also takes a global 'out' for fragment shader outputs (Mesa ast_to_hir.cpp)
        const bool io = (v130() && (is(T::kIn) || is(T::kOut) || is(T::kInout))) || ((is(T::kIn) || is(T::kOut)) && (t.flags & kTokIo) && global()) ||
                        (fs && ext[kExtGpuShader4] && is(T::kOut) && global());
        const bool storage = io || is(T::kConst) || is(T::kAttribute) || is(T::kUniform) || is(T::kVarying) || is(T::kBuffer) || is(T::kShared);
        const uint8_t prec = any_order() ? prec_qual(t.kind) : 0;
        const bool aux = is(T::kCentroid) || is(T::kSample);
        const uint32_t rank = is(T::kLayout) ? 0 : is(T::kPrecise) ? 1 : is(T::kInvariant) ? 2 : interp || aux || is(T::kPatch) ? 3 : 4;
        // GL_EXT_gpu_shader4 declares fragment shader outputs 'varying out'
        if (fs && ext[kExtGpuShader4] && is(T::kOut) && q.q == Qual::kVarying && st.kind == T::kVarying && last == 4) {
            q.q = Qual::kFragOut, st = t;
            continue;
        }
        if ((rank == 4 && !storage && !prec) || (!rank && !global())) break;
        if (!any_order() && (rank < last || (rank == last && rank && rank != 3) || (!rank && q.layout))) break;
        last = rank;
        if (!rank) {
            if (!parse_layout(q)) return false;
            --p; // the loop advances
            continue;
        }
        const bool twice = interp ? q.interp != 0 : aux ? q.aux() != 0 : is(T::kPrecise) ? q.precise : is(T::kPatch) ? q.patch : is(T::kInvariant) ? q.invariant : prec ? q.prec != 0 : q.q != Qual::kNone;
        if (twice) {
            error(t, interp ? "more than one interpolation qualifier" : aux ? "more than one of 'centroid' and 'sample'" : is(T::kPrecise) ? "duplicate 'precise' qualifier" : is(T::kPatch) ? "duplicate 'patch' qualifier"
                     : is(T::kInvariant) ? "duplicate 'invariant' qualifier" : prec ? "more than one precision qualifier"
                                         : "more than one storage qualifier");
            return false;
        }
        if (interp) q.interp = interp;
        else if (is(T::kCentroid)) q.centroid = true;
        else if (is(T::kSample)) q.sample = true;
        else if (is(T::kPrecise)) q.precise = true, sh.flags |= kShPrecise;
        else if (is(T::kPatch)) q.patch = true;
        else if (is(T::kInvariant)) q.invariant = true;
        else if (prec) q.prec = prec;
        else if (is(T::kInout)) {
            error(t, "'inout' is only allowed for function parameters");
            return false;
        } else {
            st = t;
            q.q = is(T::kConst) ? Qual::kConst : is(T::kAttribute) ? Qual::kAttribute : is(T::kUniform) ? Qual::kUniform : is(T::kVarying) ? Qual::kVarying
                  : is(T::kBuffer) ? Qual::kBuffer : is(T::kShared) ? Qual::kShared : is(T::kIn) && sh.stage == Stage::kCompute ? Qual::kIn
                  : is(T::kIn) ? in_qual(sh.stage) : out_qual(sh.stage);
            q.io = io;
        }
    }
    if (q.patch) {
        const bool out = q.io && q.q == Qual::kVertOut, in = q.io && q.q == Qual::kVertIn && sh.stage == Stage::kTessEval;
        if (!out && !in) {
            error(st, "'patch' requires a control shader output or an evaluation shader input");
            return false;
        }
        if (q.interp || q.aux()) {
            error(st, "variables of the patch have no interpolation qualifiers");
            return false;
        }
        q.q = out ? Qual::kPatchOut : Qual::kPatchIn;
    }
    if (sh.es3 && q.invariant && fs && q.q == Qual::kVarying) {
        error(st, "shader inputs cannot be invariant");
        return false;
    }
    const bool between = q.q == Qual::kVarying || vertex_qual(q.q) || patch_qual(q.q); // two shader stages
    // GL_EXT_gpu_shader4 allows them on 'varying' too
    if (q.interp && !((q.io || ext[kExtGpuShader4]) && between)) {
        error(st, "interpolation qualifiers require a vertex shader output or fragment shader input");
        return false;
    }
    if (q.invariant && !q.aux() && q.q == Qual::kFragOut) return check_layout(q);
    if ((q.invariant || q.aux()) && !between) {
        error(st, q.sample ? "'sample' requires a varying" : q.centroid ? "'centroid' requires a varying" : "'invariant' requires a varying or an output");
        return false;
    }
    return check_layout(q);
}

// { a, b, { c, d } } of GL_ARB_shading_language_420pack: one initializer for each element of t, columns for matrices
uint32_t Parser::init_list(Type t) {
    const Token at = cur();
    DepthGuard dg(*this);
    if (!dg.ok) return err_node(at);
    advance();
    const bool st = t.base == Base::kStruct && !t.arr();
    Str tn;
    tname(t, tn);
    if (t.err()) return err_node(at);
    if (!st && !t.arr() && !t.matrix() && !t.vector()) {
        Str m;
        m << "initializer list for '" << tn.c_str() << "'";
        error(at, m.c_str());
        dead = true;
        return err_node(at);
    }
    const uint32_t want = t.arr() ? (t.length() > 0 ? static_cast<uint32_t>(t.length()) : kNone) : st ? sh.structs[t.strct].count : t.matrix() ? t.cols : t.rows;
    Vec<uint32_t> args;
    bool ok = true;
    while (!is(T::kRBrace) && !dead) {
        const uint32_t i = static_cast<uint32_t>(args.size());
        const Type e = i >= want ? err_type() : t.arr() ? t.elem() : st ? sh.members[sh.structs[t.strct].first + i].type : t.matrix() ? t.col() : mk(t.base);
        uint32_t a = is(T::kLBrace) ? init_list(e) : assignment();
        if (!e.err() && !erroneous(a)) {
            if (can_conv(ty(a), e)) a = conv(a, e);
            if (ty(a) != e) type_error(a, "initializer of type", ty(a), " for an element of type ", &e);
        }
        ok = ok && ty(a) == e && !erroneous(a);
        args.push(a);
        if (!accept(T::kComma)) break;
    }
    if (!expect(T::kRBrace, "expected '}' after the initializer list")) return err_node(at);
    if (args.empty() || (want != kNone && args.size() != want)) {
        Str m;
        m << (args.size() < want ? "too few" : "too many") << " initializers for '" << tn.c_str() << "'";
        error(at, m.c_str());
        return err_node(at);
    }
    if (!ok) return err_node(at);
    if (t.arr() && want == kNone) t = t.with_length(static_cast<int32_t>(args.size()));
    return fold(node(NK::kCtor, t, at, kNone, list(args), static_cast<uint32_t>(args.size())));
}

// Dimensions after a name or type, outermost first, around those of t (GL_ARB_arrays_of_arrays: float[3] a[2] is
// float[2][3]); only the outermost may be unsized
Type Parser::array_suffix(Type t) {
    if (!is(T::kLBracket)) return t;
    const Token at = cur();
    Vec<int32_t> dims;
    bool bad = false;
    while (is(T::kLBracket)) {
        const Token lb = cur();
        advance();
        if ((t.arr() || !dims.empty()) && !ext[kExtAoA] && !bad) {
            error(lb, "arrays of arrays require GL_ARB_arrays_of_arrays");
            bad = true;
        }
        int32_t n = -1;
        if (!accept(T::kRBracket)) {
            n = const_int("array size");
            expect(T::kRBracket, "expected ']'");
            if (n <= 0 && !bad) {
                if (n != kBadInt) error(lb, "array size must be greater than zero");
                bad = true;
            }
        } else if (!dims.empty() && !bad) {
            error(lb, "only the outermost array dimension may be unsized");
            bad = true;
        }
        if (!dims.push(n)) bad = true;
    }
    if (!bad && t.arr() && t.length() < 0) {
        error(at, "only the outermost array dimension may be unsized");
        bad = true;
    }
    if (bad) return err_type();
    for (size_t i = dims.size(); i-- > 0;) t = t.array_of(dims[i]);
    return t;
}

// Members between the braces of a uniform or storage block
bool Parser::block_members(const Quals& q, Vec<Member>& mem) {
    const bool buf = q.q == Qual::kBuffer;
    const uint8_t major = q.major ? q.major : def_major[buf];
    const Packing pack = q.packing != Packing::kNone ? q.packing : def_packing[buf];
    const bool tight = pack == Packing::kStd430, fixed = pack == Packing::kStd140 || tight;
    bool placed = q.align != kNone; // with layout(offset) or layout(align)
    uint32_t end = 0;
    if (q.offset != kNone) error(q.at, "layout(offset) only applies to members of blocks");
    if (q.align != kNone && !fixed) error(q.at, "layout(align) requires a std140 or std430 block");
    while (!is(T::kRBrace) && !dead && !is(T::kEof)) {
        Quals mq;
        mq.q = q.q;
        for (bool uni = false;;) { // the only storage qualifier members may repeat
            if (is(T::kLayout) && (any_order() || (!uni && !mq.layout))) {
                if (!parse_layout(mq, kInUniform)) return false;
            } else if (const uint8_t m = buf ? mem_qual(cur().kind) : 0) {
                mq.mem |= m;
                advance();
            } else if (uni || !(uni = accept(buf ? T::kBuffer : T::kUniform))) {
                break;
            }
        }
        if (qual_start()) {
            error(cur(), "qualifier not allowed on block members");
            return false;
        }
        if (mq.align != kNone && !check_layout(mq)) return false;
        if ((mq.offset != kNone || mq.align != kNone) && !fixed) error(mq.at, "layout(offset) and layout(align) require a std140 or std430 block");
        placed |= mq.offset != kNone || mq.align != kNone;
        size_t k = 0;
        while (la(k).kind == T::kLowp || la(k).kind == T::kMediump || la(k).kind == T::kHighp) ++k;
        if (la(k).kind == T::kStruct) warn(la(k), "GLSL does not allow structure definitions in a block");
        const Token mt = cur();
        uint8_t prec = 0;
        const Type base = parse_type(prec, true);
        if (dead || base.err()) return false;
        if (base.base == Base::kVoid) error(mt, "block member cannot be void");
        if (has_sampler(sh, base)) error(mt, "samplers, images and atomic counters cannot be members of a block");
        do {
            const Token nm = cur();
            if (!expect(T::kIdent, "expected member name")) return false;
            const Type t = array_suffix(base);
            if (t.err()) return false;
            if (t.unsized() && !buf) error(nm, "uniform block member arrays must be sized");
            if (is(T::kAssign)) {
                error(cur(), "block members cannot be initialized");
                return false;
            }
            for (const Member& m : mem)
                if (m.name == nm.val) error(nm, "duplicate block member name");
            Member m{nm.val, t, (mq.major ? mq.major : major) == 2};
            m.prec = check_prec(t, prec, mt);
            const Std140 l = std140(sh, t, m.row_major, tight);
            m.mem = mq.mem | q.mem;
            m.align = mq.align != kNone ? mq.align : q.align != kNone ? q.align : 0;
            if (mq.offset != kNone && mq.offset % l.align) error(nm, "layout(offset) is not a multiple of the base alignment of the member");
            if (mq.offset != kNone && mq.offset < end) error(nm, "layout(offset) lies before the end of the previous member");
            if (mq.offset != kNone) end = mq.offset;
            const uint32_t to = m.align > l.align ? m.align : l.align;
            m.offset = (end + to - 1) & ~(to - 1), end = m.offset + l.size;
            if (end > 0x7fffffffu) return error(nm, "the block is too large"), false;
            mem.push(m);
        } while (accept(T::kComma));
        expect(T::kSemi, "expected ';' after block member");
    }
    for (size_t i = 0; i + 1 < mem.size(); ++i)
        if (sh.es3 && mem[i].type.unsized()) error(cur(), "only the last member of a shader storage block may be an unsized array");
        else if (placed && mem[i].type.unsized()) error(cur(), "arrays before members with layout(offset) or layout(align) must be sized");
    for (size_t i = 0; !placed && i < mem.size(); ++i) mem[i].offset = kNone;
    return expect(T::kRBrace, "expected '}'");
}

// uniform Name { members } [instance [ '[' size ']' ]];  the same with buffer
void Parser::uniform_block(const Quals& q) {
    const bool buf = q.q == Qual::kBuffer;
    const Token nm = cur();
    advance(), advance();
    Vec<Member> mem;
    if (!block_members(q, mem)) {
        while (!is(T::kSemi) && !is(T::kEof)) advance();
        advance();
        return;
    }
    if (mem.empty()) error(nm, "block must have at least one member");
    if (q.mem && !buf) error(nm, "memory qualifiers do not apply to uniform blocks");
    Block b;
    b.name = nm.val, b.packing = q.packing != Packing::kNone ? q.packing : def_packing[buf], b.binding = q.binding, b.storage = buf;
    Token inst = nm;
    if (is(T::kIdent)) {
        inst = cur(), b.instance = true;
        advance();
        const Type t = array_suffix(mk(Base::kVoid));
        if (t.err()) return;
        if (t.unsized()) error(inst, "block arrays must be sized");
        b.arr = t;
    }
    expect(T::kSemi, "expected ';' after block");
    if (b.binding != kNone && uint64_t{b.binding} + b.arr.count() > (buf ? sh.opt.max_storage_bindings : sh.opt.max_uniform_bindings))
        error(nm, buf ? "layout(binding) exceeds GL_MAX_SHADER_STORAGE_BUFFER_BINDINGS" : "layout(binding) exceeds GL_MAX_UNIFORM_BUFFER_BINDINGS");
    if (dead || failed) return;

    auto taken = [&](uint32_t name) {
        bool clash = lookup_local(name) != nullptr;
        for (size_t i = marks.back(); i < ents.size(); ++i) clash |= ents[i].name == name;
        const char* s = sh.names.str(name);
        if (clash || starts_with(s, "gl_")) {
            Str m;
            m << (clash ? "redefinition of '" : "identifiers starting with 'gl_' are reserved: '") << s << "'";
            error(nm, m.c_str());
        }
        return clash;
    };
    // Blocks of different interfaces may share a name, nothing else may reuse it
    bool other = false;
    for (size_t i = marks.back(); i < ents.size(); ++i)
        if (const Ent& e = ents[i]; e.name == b.name) {
            other = e.kind == kEntBlock && (e.id & kIoName || sh.blocks[e.id].storage != buf);
            if (!other) break;
        }
    if (!other && taken(b.name)) return;
    declare(b.name, kEntBlock, static_cast<uint32_t>(sh.blocks.size()));
    if (b.instance) {
        if (taken(inst.val)) return;
    } else {
        for (const Member& m : mem)
            if (taken(m.name)) return;
    }
    // The same block in another compilation unit of the stage has to match
    for (uint32_t i = 0; i < unit_blocks; ++i) {
        const Block& o = sh.blocks[i];
        if (o.name != b.name || o.storage != buf) continue;
        const Struct& os = sh.structs[o.strct];
        bool same = o.packing == b.packing && o.arr == b.arr && o.instance == b.instance && os.count == mem.size() &&
                    (o.binding == b.binding || o.binding == kNone || b.binding == kNone);
        for (uint32_t k = 0; same && k < os.count; ++k) {
            const Member& m = sh.members[os.first + k];
            same = m.name == mem[k].name && m.type == mem[k].type && m.row_major == mem[k].row_major && m.offset == mem[k].offset && m.align == mem[k].align &&
                   m.mem == mem[k].mem;
        }
        if (!same) {
            error(nm, "block declared differently in another shader of the stage");
        } else if (b.instance) {
            declare(inst.val, kEntVar, o.sym);
        } else {
            for (uint32_t k = 0; k < os.count; ++k) declare(mem[k].name, kEntVar, o.sym + k);
        }
        if (b.binding != kNone) sh.blocks[i].binding = b.binding;
        return;
    }
    Struct s;
    s.name = b.name, s.first = static_cast<uint32_t>(sh.members.size()), s.count = static_cast<uint32_t>(mem.size());
    sh.members.append(mem.data(), mem.size());
    sh.structs.push(s);
    b.strct = static_cast<uint32_t>(sh.structs.size() - 1), b.sym = static_cast<uint32_t>(sh.syms.size());
    const uint32_t id = static_cast<uint32_t>(sh.blocks.size());
    sh.blocks.push(b);
    for (uint32_t k = 0; k < (b.instance ? 1 : s.count); ++k) {
        Symbol y;
        y.name = b.instance ? inst.val : mem[k].name, y.type = b.instance ? mk_struct(b.strct) : mem[k].type;
        if (b.instance) y.type = y.type.wrap(b.arr);
        else y.memb = k;
        y.mem = b.instance ? q.mem : mem[k].mem;
        y.qual = q.q, y.flags = kSymGlobal, y.block = id, y.line = nm.line;
        for (uint32_t g : sh.globals)
            if (g < unit_syms && sh.syms[g].name == y.name)
                error(nm, "global variable declared with a different type in another shader of the stage");
        sh.syms.push(y);
        const uint32_t sid = static_cast<uint32_t>(sh.syms.size() - 1);
        declare(y.name, kEntVar, sid);
        sh.globals.push(sid);
    }
}

// Vertices of the input or output primitive, 0 before the layout that tells
int32_t Parser::vertex_count(bool out) const {
    if (out) return sh.patch_vertices == kNone ? 0 : static_cast<int32_t>(sh.patch_vertices);
    if (sh.stage != Stage::kGeometry) return static_cast<int32_t>(sh.opt.max_patch_vertices);
    return sh.gs_has_in ? static_cast<int32_t>(gs_prim_vertices(sh.gs_in)) : 0;
}

// A layout sizes every array with an element per vertex; sizes and indices used before have to fit
void Parser::set_vertices(bool out, const Token& at) {
    const int32_t n = vertex_count(out);
    const Qual q = out ? Qual::kVertOut : Qual::kVertIn;
    for (Symbol& s : sh.syms) {
        if (s.qual != q || !s.type.arr()) continue;
        const int32_t len = s.type.length();
        if ((len > 0 && len != n) || s.max_vertex >= n)
            error(at, out ? "output array size or index does not match layout(vertices)" : "input array size or index does not match the input primitive");
        s.type = s.type.with_length(n);
    }
    for (IoBlock& b : sh.io_blocks)
        if (b.qual == q) b.arr = b.arr.with_length(n);
}

// Size of such an array: that of the layout if known, all explicit ones have to agree
int32_t Parser::vertex_size(bool out, int32_t n, const Token& at) {
    const int32_t count = vertex_count(out);
    if (n > 0) {
        const int32_t want = count ? count : vertex_len[out];
        if (want && n != want)
            error(at, !count ? "arrays of the vertices have different sizes" : out ? "output array size does not match layout(vertices)"
                      : sh.stage == Stage::kGeometry ? "input array size does not match the input primitive" : "input array size is not gl_MaxPatchVertices");
        vertex_len[out] = n;
    }
    return count ? count : n;
}

// Transform feedback buffer of an output: its own or def; a stride holds for the whole buffer
uint8_t Parser::xfb_buffer(const Quals& q, uint8_t def) {
    if (q.xfb_buffer != kNone && q.xfb_buffer >= sh.opt.max_xfb_buffers) {
        error(q.at, "layout(xfb_buffer) exceeds gl_MaxTransformFeedbackBuffers");
        return def;
    }
    const uint8_t b = q.xfb_buffer != kNone ? static_cast<uint8_t>(q.xfb_buffer) : def;
    if (q.xfb_stride == kNone) return b;
    uint32_t& s = sh.xfb_stride[b];
    if (q.xfb_stride % 4) error(q.at, "layout(xfb_stride) must be a multiple of 4");
    else if (q.xfb_stride / 4 > sh.opt.max_xfb_components) error(q.at, "layout(xfb_stride) exceeds gl_MaxTransformFeedbackInterleavedComponents");
    else if (s != kNone && s != q.xfb_stride) error(q.at, "different layout(xfb_stride) for the same buffer");
    else s = q.xfb_stride;
    return b;
}

// layout(local_size_x = X, local_size_y = Y, local_size_z = Z) in;
void Parser::local_size(const Quals& q) {
    const uint32_t s[3] = {q.size_x == kNone ? 1 : q.size_x, q.size_y == kNone ? 1 : q.size_y, q.size_z == kNone ? 1 : q.size_z};
    for (uint32_t k = 0; k < 3; ++k) {
        if (!s[k]) return error(q.at, "the local size must not be zero");
        if (s[k] > sh.opt.max_group_size[k]) return error(q.at, "the local size exceeds gl_MaxComputeWorkGroupSize");
        if (sh.local_size[0] && sh.local_size[k] != s[k]) return error(q.at, "conflicting local sizes in layout qualifiers");
    }
    if (uint64_t{s[0]} * s[1] * s[2] > sh.opt.max_group_invocations) return error(q.at, "the local size exceeds GL_MAX_COMPUTE_WORK_GROUP_INVOCATIONS");
    for (uint32_t k = 0; k < 3; ++k) sh.local_size[k] = s[k];
    for (uint32_t i = 0; i < sh.prelude_syms; ++i)
        for (uint32_t k = 0; k < 3 && sh.syms[i].bi == Bi::kGroupSize; ++k) sh.consts[sh.syms[i].value + k] = s[k];
}

// layout(vertices = N) out;  layout(domain, spacing, winding, point_mode) in;
void Parser::tess_layout(const Quals& q) {
    if (q.vertices != kNone) {
        if (!q.vertices || q.vertices > sh.opt.max_patch_vertices) return error(q.at, "layout(vertices) must be 1 to gl_MaxPatchVertices");
        if (sh.patch_vertices != kNone && sh.patch_vertices != q.vertices) return error(q.at, "conflicting layout(vertices)");
        const bool first = sh.patch_vertices == kNone;
        sh.patch_vertices = q.vertices;
        if (first) set_vertices(true, q.at);
        return;
    }
    for (uint32_t k = 0; k < sizeof(kTessLayouts) / sizeof(kTessLayouts[0]); ++k) {
        if (!(q.tess >> k & 1u)) continue;
        const TessLayout& l = kTessLayouts[k];
        if (!l.group) {
            sh.point_mode = true;
            continue;
        }
        const uint8_t old = l.group == kTessDomain ? static_cast<uint8_t>(sh.domain) : l.group == kTessSpacing ? static_cast<uint8_t>(sh.spacing) : sh.ccw;
        if ((sh.tess_set & l.group) && old != l.value) return error(q.at, "conflicting layout qualifiers of the evaluation shader");
        sh.tess_set |= l.group;
        if (l.group == kTessDomain) sh.domain = static_cast<Domain>(l.value);
        else if (l.group == kTessSpacing) sh.spacing = static_cast<Spacing>(l.value);
        else sh.ccw = l.value;
    }
}

// Vertex stream of an output
uint8_t Parser::stream_of(const Quals& q) const {
    return q.stream != kNone ? static_cast<uint8_t>(q.stream) : def_stream;
}

// layout(primitive, invocations = N) in;  layout(primitive, max_vertices = N, stream = N) out;  layout(xfb_buffer = N, xfb_stride = N) out;
void Parser::stage_layout(const Quals& q) {
    const Token& at = q.at;
    if (q.size_x != kNone || q.size_y != kNone || q.size_z != kNone) return local_size(q);
    if (q.early) {
        sh.flags |= kShEarlyTests;
        return;
    }
    if (q.tess || q.vertices != kNone) return tess_layout(q);
    const bool in = q.q == Qual::kVertIn, xfb = q.xfb_buffer != kNone || q.xfb_stride != kNone;
    const bool other = xfb || q.invocations != kNone || q.stream != kNone;
    if ((!q.prims && q.max_vertices == kNone && !other) || q.xfb_offset != kNone) return error(at, "layout qualifier without a declaration");
    if (xfb) def_xfb = xfb_buffer(q, def_xfb);
    if (q.stream != kNone) def_stream = static_cast<uint8_t>(q.stream);
    if (q.invocations != kNone) {
        if (!in) return error(at, "layout(invocations) only applies to geometry shader inputs");
        if (!q.invocations || q.invocations > sh.opt.max_geometry_invocations) return error(at, "layout(invocations) must be 1 to GL_MAX_GEOMETRY_SHADER_INVOCATIONS");
        if (sh.gs_invocations != kNone && sh.gs_invocations != q.invocations) return error(at, "conflicting layout(invocations)");
        sh.gs_invocations = q.invocations;
    }
    if (!q.prims && q.max_vertices == kNone) return;
    const GsLayout* l = nullptr;
    for (uint32_t k = 0; k < sizeof(kGsLayouts) / sizeof(kGsLayouts[0]); ++k)
        if (q.prims == 1u << k) l = &kGsLayouts[k];
    if ((l && !(l->use & (in ? 1 : 2))) || (in && q.max_vertices != kNone)) return error(at, "layout qualifier not allowed here");
    if (l) {
        bool& has = in ? sh.gs_has_in : sh.gs_has_out;
        GsPrim& prim = in ? sh.gs_in : sh.gs_out;
        if (has && prim != l->prim) return error(at, "conflicting primitive types in layout qualifiers");
        const bool first = !has;
        has = true, prim = l->prim;
        if (in && first) set_vertices(false, at);
    }
    if (q.max_vertices == kNone) return;
    if (q.max_vertices > sh.opt.max_geometry_vertices) error(at, "max_vertices exceeds gl_MaxGeometryOutputVertices");
    else if (sh.gs_max_vertices != kNone && sh.gs_max_vertices != q.max_vertices) error(at, "conflicting max_vertices in layout qualifiers");
    else sh.gs_max_vertices = q.max_vertices;
}

// Shader inputs and outputs are numeric, from GLSL 1.50 on also structures of such members
bool Parser::io_base_ok(const Type& t) const {
    if (t.base == Base::kStruct) return sh.v150() && !has_base(sh, t, Base::kBool) && !has_sampler(sh, t);
    return t.base == Base::kFloat || (t.integer() && int130());
}

// Redeclaration of the built-in block: gives arrays their size and hides the members it leaves out
void Parser::per_vertex(const Quals& q, const Vec<Symbol>& mem, const Token& nm) {
    const bool in = q.q == Qual::kVertIn;
    Vec<uint32_t> own; // members of the built-in block
    bool arrays = false; // which has an element per vertex
    for (uint32_t k = 0; k < sh.prelude_syms; ++k) {
        const Symbol& s = sh.syms[k];
        const Bi b = s.bi;
        if (per_vertex_member(b) && (s.qual == Qual::kVertIn) == in) own.push(k);
        arrays |= per_vertex_member(b) && s.qual == q.q && vertex_qual(q.q);
    }
    if (sh.stage == Stage::kFragment) own.clear();
    if (pv_decl[in]) return error(nm, "gl_PerVertex redeclared twice");
    if (sh.per_vertex_bare[in]) return error(nm, "gl_PerVertex redeclared after one of its members was used");
    if (!in && pv_alone) return error(nm, "gl_PerVertex redeclared after one of its members");
    uint32_t mask = 1u << 31;
    for (uint32_t k : own) sh.syms[k].hidden = true;
    for (const Symbol& m : mem) {
        Symbol* o = nullptr;
        for (uint32_t k : own)
            if ((arrays ? sh.syms[k].io_name : sh.syms[k].name) == m.io_name && !view_ext(sh.syms[k])) o = &sh.syms[k];
        const bool arr = o && o->type.dims() > (arrays ? 1u : 0u);
        // The vertex shader extensions put these into the block, too
        for (uint32_t k = 0; !o && sh.stage == Stage::kVertex && k < sh.prelude_syms; ++k)
            if (Symbol& s = sh.syms[k]; (s.bi == Bi::kLayer || s.bi == Bi::kViewport) && s.name == m.io_name && !view_ext(s)) o = &s;
        if (!o || o->type.base_elem() != m.type.base_elem() || arr != (m.type.array != 0) || m.type.dims() > 1) {
            error(nm, "gl_PerVertex redeclared with a member the built-in block does not have");
            continue;
        }
        const uint32_t max = max_elems(o->bi);
        if (m.type.array > 0 && static_cast<uint32_t>(m.type.array) > max) error(nm, "array in gl_PerVertex exceeds its maximum size");
        else if (m.type.array > 0 && (arrays ? o->type.dims() > 1 : true)) o->type.array = m.type.array;
        o->hidden = false;
        if (per_vertex_member(o->bi)) mask |= 1u << static_cast<uint32_t>(o->bi); // geometry shaders do not read the others
        if (m.xfb_offset != kNone) o->xfb_offset = m.xfb_offset, o->xfb_buffer = m.xfb_buffer;
        o->stream = m.stream;
    }
    sum_distances(nm);
    pv_decl[in] = true;
    if (sh.per_vertex[in] && sh.per_vertex[in] != mask) error(nm, "gl_PerVertex redeclared differently in another shader of the stage");
    sh.per_vertex[in] = mask;
}

// in / out Name { members } [instance [ '[' size ']' ]];
void Parser::io_block(const Quals& q) {
    const Token nm = cur();
    const bool gin = q.q == Qual::kVertIn, varr = vertex_qual(q.q), in = gin || q.q == Qual::kPatchIn || (q.q == Qual::kVarying && sh.stage == Stage::kFragment);
    advance(), advance();
    Vec<Symbol> mem;
    uint32_t next_loc = q.loc; // of a member without a location of its own
    bool with_loc = false, without = false;
    const uint8_t xfb = in ? 0 : xfb_buffer(q, def_xfb), stream = in ? 0 : stream_of(q);
    uint32_t next_xfb = q.xfb_offset;
    while (!is(T::kRBrace) && !is(T::kEof) && !dead) {
        Quals mq;
        mq.q = q.q, mq.io = q.io;
        bool io = false;
        for (; qual_start() || is(T::kLayout); advance()) {
            if (is(T::kLayout)) {
                if (!parse_layout(mq, kInIo)) dead = true;
                --p; // the loop advances
                if (dead) break;
                continue;
            }
            const uint16_t interp = is(T::kFlat) ? kSymFlat : is(T::kSmooth) ? kSymSmooth : is(T::kNoPerspective) ? kSymNoPersp : 0;
            if (interp && !mq.interp) mq.interp = interp;
            else if ((is(T::kCentroid) || is(T::kSample)) && !mq.aux()) (is(T::kSample) ? mq.sample : mq.centroid) = true;
            else if (is(T::kPrecise) && !mq.precise) mq.precise = true, sh.flags |= kShPrecise;
            else if (is(T::kInvariant) && !mq.invariant && !in) mq.invariant = true;
            else if (is(T::kPatch) && q.patch) {} // repeats the one of the block
            else if (is(in ? T::kIn : T::kOut) && !io) io = true;
            else if (dead) break;
            else {
                error(cur(), "qualifier not allowed on an interface block member");
                dead = true;
            }
        }
        if (!dead && !check_layout(mq)) dead = true;
        if (!in && mq.layout && xfb_buffer(mq, xfb) != xfb) error(mq.at, "layout(xfb_buffer) differs from that of the block");
        if (mq.stream != kNone && mq.stream != stream) error(mq.at, "layout(stream) differs from that of the block");
        if (is(T::kStruct)) error(cur(), "structures cannot be defined in an interface block");
        const Token mt = cur();
        uint8_t prec = 0;
        const Type base = parse_type(prec, true);
        if (dead || base.err()) break;
        do {
            const Token n = cur();
            if (!expect(T::kIdent, "expected member name")) break;
            Symbol s;
            s.name = kNone, s.io_name = n.val, s.type = array_suffix(base), s.qual = q.q, s.line = n.line;
            if (s.type.err()) break;
            if (!io_base_ok(s.type.base_elem())) error(mt, "interface block members must be numeric");
            const uint16_t interp = mq.interp ? mq.interp : q.interp;
            const bool ints = s.type.integer() || (s.type.base == Base::kStruct && (has_base(sh, s.type, Base::kInt) || has_base(sh, s.type, Base::kUint)));
            if (ints && sh.stage == Stage::kFragment && interp != kSymFlat) error(n, "integer fragment shader inputs must be qualified 'flat'");
            s.stream = stream;
            s.flags = static_cast<uint16_t>(kSymGlobal | interp | (mq.aux() ? mq.aux() : q.aux()) |
                                            (mq.invariant || q.invariant ? kSymInvariant : 0));
            if (is(T::kAssign)) {
                error(cur(), "interface block members cannot be initialized");
                dead = true;
            }
            (mq.loc != kNone ? with_loc : without) = true;
            if (mq.loc != kNone) next_loc = mq.loc;
            s.loc = next_loc;
            if (next_loc != kNone) next_loc += slots(sh, s.type);
            if (mq.component != kNone) s.comp = check_component(mq, s.type, n);
            if (mq.xfb_offset != kNone) next_xfb = mq.xfb_offset;
            // Without an offset of the block only members with their own are captured
            if (mq.xfb_offset != kNone || q.xfb_offset != kNone) s.xfb_offset = next_xfb, next_xfb += comps(sh, s.type) * 4;
            s.xfb_buffer = xfb;
            if (s.xfb_offset != kNone && s.type.unsized()) error(n, "unsized arrays cannot be captured by transform feedback");
            const char* ms = sh.names.str(n.val);
            if (!builtin && starts_with(ms, "gl_") && !str_eq(sh.names.str(nm.val), "gl_PerVertex")) error(n, "identifiers starting with 'gl_' are reserved");
            for (const Symbol& o : mem)
                if (o.io_name == n.val) error(n, "duplicate interface block member name");
            mem.push(s);
        } while (accept(T::kComma));
        expect(T::kSemi, "expected ';' after interface block member");
    }
    if (!expect(T::kRBrace, "expected '}'")) return;
    if (mem.empty()) error(nm, "interface block must have at least one member");
    if (q.loc == kNone && with_loc && without) error(nm, "either all or none of the members need a location in a block without one");
    if (q.component != kNone) error(q.at, "layout(component) does not apply to blocks");
    IoBlock b;
    b.name = nm.val, b.qual = q.q, b.count = static_cast<uint32_t>(mem.size());
    Token inst = nm;
    if (is(T::kIdent)) {
        inst = cur(), b.instance = true;
        advance();
        const Type t = array_suffix(mk(Base::kVoid));
        if (t.err()) return;
        b.arr = t;
    }
    expect(T::kSemi, "expected ';' after interface block");
    if (dead || failed) return;
    if (varr && !b.arr.arr()) return error(nm, "blocks with a value per vertex must be arrays");
    if (!varr && b.arr.unsized()) return error(inst, "interface block arrays must be sized");
    if (!varr && b.arr.arr() && with_loc) error(inst, "members of a block array cannot have a location"); // GLSL 4.50 section 4.4.1
    if (varr) b.arr = b.arr.with_length(vertex_size(!gin, b.arr.length(), inst));
    const char* bs = sh.names.str(b.name);
    if (!builtin && starts_with(bs, "gl_")) {
        const bool known = str_eq(bs, "gl_PerVertex") && (varr ? str_eq(sh.names.str(inst.val), gin ? "gl_in" : "gl_out") : !b.instance);
        if (!known) return error(nm, "identifiers starting with 'gl_' are reserved");
        if (b.arr.dims() > (varr ? 1u : 0u)) return error(inst, "gl_PerVertex redeclared with other array dimensions");
        return per_vertex(q, mem, nm);
    }
    auto taken = [&](uint32_t name) {
        const char* s = sh.names.str(name);
        const bool clash = lookup_local(name) != nullptr, res = !builtin && starts_with(s, "gl_");
        if (clash || res) {
            Str m;
            m << (clash ? "redefinition of '" : "identifiers starting with 'gl_' are reserved: '") << s << "'";
            error(nm, m.c_str());
        }
        return clash || res;
    };
    // Blocks of different interfaces may share a name, nothing else may reuse it
    const Ent* e = lookup_local(b.name);
    if (!(e && e->kind == kEntBlock) && taken(b.name)) return;
    if (b.instance && taken(inst.val)) return;
    for (const Symbol& m : mem) {
        if (b.instance) break;
        if (taken(m.io_name)) return;
    }
    uint32_t id = kNone;
    for (uint32_t i = 0; i < sh.io_blocks.size(); ++i) {
        const IoBlock& o = sh.io_blocks[i];
        if (o.name != b.name || o.qual != b.qual) continue;
        if (i >= unit_io) return error(nm, "interface block name used twice");
        // The same block in another compilation unit of the stage has to match
        bool same = o.count == b.count && o.instance == b.instance && (varr ? o.arr.elem() == b.arr.elem() : o.arr == b.arr);
        for (uint32_t k = 0; same && k < o.count; ++k) {
            const Symbol& m = sh.syms[o.first + k];
            same = m.io_name == mem[k].io_name && m.type.base_elem() == mem[k].type.base_elem() && m.loc == mem[k].loc &&
                   m.comp == mem[k].comp && m.xfb_offset == mem[k].xfb_offset && m.xfb_buffer == mem[k].xfb_buffer &&
                   ((m.flags ^ mem[k].flags) & (kSymInterp | kSymAux)) == 0 && m.stream == mem[k].stream;
        }
        if (!same) return error(nm, "interface block declared differently in another shader of the stage");
        id = i;
    }
    if (id == kNone) {
        id = static_cast<uint32_t>(sh.io_blocks.size()), b.first = static_cast<uint32_t>(sh.syms.size());
        sh.io_blocks.push(b);
        for (Symbol& m : mem) {
            Str full;
            full << sh.names.str(b.name) << '.' << sh.names.str(m.io_name); // intern() may move the names
            m.name = sh.names.intern(full.c_str(), full.v.size()), m.io_block = id;
            m.type = m.type.wrap(b.arr);
            sh.syms.push(m);
            sh.globals.push(static_cast<uint32_t>(sh.syms.size() - 1));
        }
    }
    declare(b.name, kEntBlock, id | kIoName);
    if (b.instance) return declare(inst.val, kEntIoBlock, id);
    for (uint32_t k = 0; k < b.count; ++k) declare(mem[k].io_name, kEntVar, sh.io_blocks[id].first + k);
}

Type Parser::struct_spec() {
    DepthGuard dg(*this);
    if (!dg.ok) return err_type();
    const Token at = cur();
    advance();
    uint32_t name = kNone;
    if (is(T::kIdent)) name = cur().val, advance();
    // GLSL 1.10 section 3.7 reserves "gl_" identifiers; Mesa applies it to structure and member names too
    if (!builtin && name != kNone && starts_with(sh.names.str(name), "gl_")) error(at, "identifiers starting with 'gl_' are reserved");
    if (!expect(T::kLBrace, "expected '{' in structure definition")) return err_type();
    if (!global() && !builtin && name != kNone && lookup_local(name)) {
        error(at, "structure name redefined in this scope");
    }
    Vec<Member> mem;
    while (!is(T::kRBrace) && !dead && !is(T::kEof)) {
        uint8_t prec = 0;
        if (qual_start()) error(cur(), "qualifiers are not allowed on structure members");
        const Token mt = cur();
        size_t k = 0;
        while (la(k).kind == T::kLowp || la(k).kind == T::kMediump || la(k).kind == T::kHighp) ++k;
        // GLSL 1.20 and ES 1.00 section 4.1.8 drop the named embedded structures GLSL 1.10 allows
        if (la(k).kind == T::kStruct && (sh.es || sh.version >= 120))
            error(la(k), "embedded structure definitions require GLSL 1.10");
        const Type base = parse_type(prec, true);
        if (base.base == Base::kVoid) error(mt, "structure member cannot be void");
        do {
            const Token nm = cur();
            if (!expect(T::kIdent, "expected member name")) return err_type();
            if (!builtin && starts_with(sh.names.str(nm.val), "gl_")) error(nm, "identifiers starting with 'gl_' are reserved");
            const Type t = array_suffix(base);
            if (t.unsized()) error(nm, "structure member arrays must be sized");
            if (t.base == Base::kImage || t.base == Base::kAtomic) error(nm, "images and atomic counters cannot be structure members");
            for (const Member& m : mem)
                if (m.name == nm.val) error(nm, "duplicate structure member name");
            Member m{nm.val, t};
            m.prec = sh.es3 ? check_prec(t, prec, mt) : prec;
            mem.push(m);
        } while (accept(T::kComma));
        expect(T::kSemi, "expected ';' after structure member");
    }
    expect(T::kRBrace, "expected '}'");
    if (mem.empty()) error(at, "structure must have at least one member");
    Struct s;
    s.name = name != kNone ? name : sh.names.intern("<anonymous>", 11);
    s.first = static_cast<uint32_t>(sh.members.size()), s.count = static_cast<uint32_t>(mem.size());
    // A structure an earlier compilation unit defined identically is the same type (GLSL 1.20 section 4.3.6)
    uint32_t id = kNone;
    for (uint32_t i = 0; i < unit_structs && name != kNone && id == kNone; ++i) {
        const Struct& o = sh.structs[i];
        bool same = o.name == name && o.count == mem.size();
        for (uint32_t k = 0; same && k < o.count; ++k)
            same = sh.members[o.first + k].name == mem[k].name && sh.members[o.first + k].type == mem[k].type;
        if (same) id = i;
    }
    if (id == kNone) {
        sh.members.append(mem.data(), mem.size());
        sh.structs.push(s);
        id = static_cast<uint32_t>(sh.structs.size() - 1);
    }
    if (name != kNone) {
        bool fn_clash = false; // types still share the function namespace in GLSL 1.10
        for (size_t i = marks.back(); i < ents.size(); ++i) fn_clash |= ents[i].name == name && ents[i].kind == kEntFn;
        if (const Ent* e = lookup_local(name); (e || fn_clash) && !builtin) {
            Str m;
            m << "redefinition of '" << sh.names.str(name) << "'";
            error(at, m.c_str());
        }
        declare(name, kEntStruct, id);
    }
    return mk_struct(id);
}

Type Parser::parse_type(uint8_t& prec, bool allow_array) {
    prec = 0;
    for (; const uint8_t p = prec_qual(cur().kind); advance()) prec = p;
    const Token t = cur();
    Type ty_;
    if (t.kind == T::kTypeName) ty_ = kTypeKws[t.val].type, advance();
    else if (t.kind == T::kVoid) ty_ = mk(Base::kVoid), advance();
    else if (t.kind == T::kStruct) ty_ = struct_spec();
    else if (t.kind == T::kIdent && lookup(t.val) && lookup(t.val)->kind == kEntStruct)
        ty_ = mk_struct(lookup(t.val)->id), advance();
    else {
        syntax("expected type name");
        return err_type();
    }
    if (allow_array && is(T::kLBracket)) {
        ty_ = array_suffix(ty_);
        if (!ty_.err() && (sh.es || sh.version < 120)) error(t, "array types require GLSL 1.20");
    }
    if (prec && !sh.es && !ty_.numeric() && !has_sampler(sh, ty_) && !ty_.err())
        error(t, "precision qualifiers only apply to floating-point, integer and sampler types");
    return ty_;
}

// Precision of a variable, parameter or result of type t declared with prec; 0 without any
uint8_t Parser::check_prec(const Type& t, uint8_t prec, const Token& at) {
    if (builtin || t.err()) return prec;
    if (sh.es3) {
        if (t.base == Base::kAtomic && prec && prec != kPrecHigh) error(at, "the precision of atomic counters is highp");
        if (prec || t.base == Base::kBool || t.base == Base::kVoid || t.base == Base::kStruct) return prec;
        const Type k = prec_type(t);
        for (size_t i = precs.size(); i-- > 0;)
            if (precs[i].type == k) return precs[i].prec;
        Str m, tn;
        m << "no precision specified for '" << tname(k, tn) << "' (missing default precision statement)";
        error(at, m.c_str());
        return 0;
    }
    if (!sh.es || prec || sh.stage != Stage::kFragment || t.elem().base != Base::kFloat || precf.back()) return prec;
    error(at, "no precision specified for float (missing default precision statement)");
    return 0;
}

// GLSL ES 3.10 section 4.7.4
void Parser::default_precisions() {
    const bool fs = sh.stage == Stage::kFragment;
    if (!fs) precs.push({mk(Base::kFloat), kPrecHigh});
    precs.push({mk(Base::kInt), fs ? kPrecMedium : kPrecHigh});
    precs.push({mk_samp(Samp::k2D), kPrecLow}), precs.push({mk_samp(Samp::kCube), kPrecLow});
    for (uint32_t k = 0; k < kNumTypeKws; ++k)
        if (kTypeKws[k].type.base == Base::kAtomic) precs.push({kTypeKws[k].type, kPrecHigh});
}

void Parser::precision_stmt() {
    const Token at = cur();
    advance();
    const uint8_t prec = prec_qual(cur().kind);
    if (!prec) {
        syntax("expected precision qualifier");
        return;
    }
    advance();
    const Token tt = cur();
    if (!is(T::kTypeName)) {
        syntax("expected type in precision statement");
        return;
    }
    const Type t = kTypeKws[tt.val].type;
    advance();
    if (t == mk(Base::kFloat)) precf.back() = 1;
    else if (t != mk(Base::kInt) && !has_sampler(sh, t)) error(tt, "precision statement requires float, int or a sampler type");
    if (sh.es3 && t.base == Base::kAtomic && prec != kPrecHigh) error(at, "the precision of atomic counters is highp");
    precs.push({t, prec});
    expect(T::kSemi, "expected ';' after precision statement");
}

void Parser::invariant_stmt() {
    advance();
    do {
        const Token nm = cur();
        if (!expect(T::kIdent, "expected identifier after 'invariant'")) return;
        const Ent* e = lookup(nm.val);
        if (!e || e->kind != kEntVar) {
            error(nm, "undeclared identifier in invariant declaration");
            continue;
        }
        Symbol& s = sh.syms[e->id];
        const bool out = s.qual == Qual::kVarying || s.qual == Qual::kFragOut || s.qual == Qual::kVertOut || s.qual == Qual::kPatchOut;
        if (!out && (s.bi == Bi::kNone || s.bi == Bi::kState || s.bi == Bi::kAttrib))
            error(nm, "only varyings and built-in special variables can be declared invariant");
        else if (s.flags & kSymUsed) error(nm, "invariant declaration after a use of the variable"); // GLSL 1.20 section 4.6.1
        else if (sh.es3 && ((s.flags & kSymReadOnly) || (s.qual == Qual::kVarying && sh.stage == Stage::kFragment))) error(nm, "only shader outputs can be declared invariant");
        s.flags |= kSymInvariant;
    } while (accept(T::kComma));
    expect(T::kSemi, "expected ';'");
}

// precise a, b; (GL_ARB_gpu_shader5) names variables of the same scope before their first use
void Parser::precise_stmt() {
    advance();
    sh.flags |= kShPrecise;
    do {
        const Token nm = cur();
        if (!expect(T::kIdent, "expected identifier after 'precise'")) return;
        const Ent* e = lookup_local(nm.val);
        if (!e && global()) e = lookup(nm.val);
        if (!e || e->kind != kEntVar) error(nm, "precise declaration of an identifier that is no variable of this scope");
        else if (sh.syms[e->id].flags & kSymUsed) error(nm, "precise declaration after a use of the variable");
    } while (accept(T::kComma));
    expect(T::kSemi, "expected ';'");
}

// The component a layout places the first one of a variable in (GL_ARB_enhanced_layouts)
uint8_t Parser::check_component(const Quals& q, const Type& t, const Token& nm) {
    if (t.base == Base::kStruct || t.cols > 1) error(nm, "layout(component) does not apply to matrices and structures");
    else if (q.component + t.rows > 4) error(nm, "layout(component) leaves too few components for the type");
    else return static_cast<uint8_t>(q.component);
    return kNoComp;
}

// Elements of a built-in array at most
uint32_t Parser::max_elems(Bi b) const {
    return b == Bi::kTexCoord ? sh.opt.max_texture_coords : b == Bi::kCullDistance ? sh.opt.max_cull_distances : sh.opt.max_clip_planes;
}

// The sizes of gl_ClipDistance and gl_CullDistance have a limit of their own (GL_ARB_cull_distance)
void Parser::sum_distances(const Token& nm) {
    uint32_t n = 0;
    for (uint32_t k = 0; k < sh.prelude_syms; ++k)
        if (const Symbol& s = sh.syms[k]; is_distance(s.bi) && s.qual == out_qual(sh.stage) && s.type.array > 0) n += static_cast<uint32_t>(s.type.array);
    if (sh.opt.max_cull_distances && n > sh.opt.max_cull_distances) error(nm, "clip and cull distances exceed gl_MaxCombinedClipAndCullDistances");
}

// Built-in variables that may be declared again to give them a size, an interpolation qualifier or a place in a
// transform feedback buffer
void Parser::redeclare_builtin(const Quals& q, const Type& t, const Token& nm, uint32_t init) {
    const Ent* e = lookup(nm.val);
    Symbol* s = e && e->kind == kEntVar && global() && init == kNone && q.q == Qual::kVarying ? &sh.syms[e->id] : nullptr;
    const bool xfb = s && q.io && sh.stage != Stage::kFragment && (q.xfb_buffer != kNone || q.xfb_offset != kNone || q.xfb_stride != kNone);
    if (xfb) {
        const uint8_t b = xfb_buffer(q, def_xfb);
        if (q.xfb_offset != kNone) s->xfb_offset = q.xfb_offset, s->xfb_buffer = b;
        if (q.xfb_offset != kNone && t.unsized()) error(nm, "unsized arrays cannot be captured by transform feedback");
    }
    if (s && sh.stage == Stage::kGeometry && q.stream != kNone) s->stream = stream_of(q);
    if (s && sh.stage != Stage::kFragment && per_vertex_member(s->bi)) {
        pv_alone = true;
        if (pv_decl[0]) return error(nm, "member of gl_PerVertex redeclared outside of its redeclaration");
    }
    if (const char* x = s ? view_ext(*s) : nullptr) return need_ext(nm, *s, x);
    if (s && (s->bi == Bi::kTexCoord || (is_distance(s->bi) && q.io && !q.interp)) && t.arr()) {
        const bool tc = s->bi == Bi::kTexCoord;
        if (t.elem() != s->type.elem())
            error(nm, tc ? "gl_TexCoord can only be redeclared as an array of vec4"
                         : "clip and cull distances can only be redeclared as arrays of float");
        else if (t.array > 0 && static_cast<uint32_t>(t.array) > max_elems(s->bi))
            error(nm, tc ? "gl_TexCoord size exceeds gl_MaxTextureCoords" : s->bi == Bi::kClipDistance ? "gl_ClipDistance size exceeds gl_MaxClipDistances"
                                                                                                       : "gl_CullDistance size exceeds gl_MaxCullDistances");
        else if (s->max_index >= t.array && t.array > 0)
            error(nm, "built-in array redeclared smaller than an index already used");
        else s->type.array = t.array, sum_distances(nm);
        return;
    }
    // GL_ARB_fragment_coord_conventions: before any use, and always with the same qualifiers
    if (s && s->bi == Bi::kFragCoord && ext[kExtFragCoord] && t == s->type && !q.interp && !q.aux() && !q.invariant) {
        if (coord_used && !coord_decl) error(nm, "gl_FragCoord redeclared after its first use");
        else if (coord_decl && coord != q.coord) error(nm, "gl_FragCoord redeclared with different layout qualifiers");
        coord_decl = true, coord = q.coord;
        return;
    }
    // GL_ARB_conservative_depth: before any use, and always with the same qualifiers
    Symbol* d = e && e->kind == kEntVar && global() && init == kNone && q.q == Qual::kFragOut && q.io ? &sh.syms[e->id] : nullptr;
    if (d && d->bi == Bi::kFragDepth && (ext[kExtConsDepth] || ext[kExtAmdConsDepth]) && t == d->type && !q.invariant) {
        const uint8_t depth = q.depth ? q.depth : 1;
        if (depth_used && !depth_decl) error(nm, "gl_FragDepth redeclared after its first use");
        else if (depth_decl && depth_decl != depth) error(nm, "gl_FragDepth redeclared with different layout qualifiers");
        depth_decl = depth;
        return;
    }
    const bool color = s && (s->bi == Bi::kFrontColor || s->bi == Bi::kBackColor || s->bi == Bi::kFrontSecondaryColor ||
                             s->bi == Bi::kBackSecondaryColor || s->bi == Bi::kColor || s->bi == Bi::kSecondaryColor);
    if (xfb && t == s->type && !q.interp) return;
    if (color && q.io && t == s->type) {
        s->flags = static_cast<uint16_t>((s->flags & ~kSymInterp) | q.interp | q.aux() |
                                         (q.invariant ? kSymInvariant : 0));
        return;
    }
    error(nm, "identifiers starting with 'gl_' are reserved");
    Symbol n; // declared anyway to avoid follow-on errors
    n.name = nm.val, n.type = t, n.line = nm.line;
    sh.syms.push(n);
    declare(nm.val, kEntVar, static_cast<uint32_t>(sh.syms.size() - 1));
}

// What GLSL ES 3 forbids besides (GLSL ES 3.10 sections 4.3.4 and 4.3.6)
void Parser::es3_type(const Quals& q, const Type& t, const Token& nm) {
    if (q.q == Qual::kAttribute && t.arr()) return error(nm, "vertex shader inputs cannot be arrays");
    if (q.q == Qual::kFragOut && t.dims() > 1) return error(nm, "fragment shader outputs cannot be arrays of arrays");
    if (q.q != Qual::kVarying) return;
    if (t.dims() > 1) return error(nm, "vertex shader outputs and fragment shader inputs cannot be arrays of arrays");
    const bool st = t.base == Base::kStruct;
    if (st && t.arr()) return error(nm, "vertex shader outputs and fragment shader inputs cannot be arrays of structures");
    for (uint32_t i = 0; st && i < sh.structs[t.strct].count; ++i)
        if (const Type& m = sh.members[sh.structs[t.strct].first + i].type; m.arr() || m.base == Base::kStruct)
            return error(nm, "structures of vertex shader outputs and fragment shader inputs cannot contain arrays or structures");
    const bool ints = t.integer() || (st && (has_base(sh, t, Base::kInt) || has_base(sh, t, Base::kUint)));
    if (ints && q.interp != kSymFlat && sh.stage == Stage::kVertex) error(nm, "integer vertex shader outputs must be qualified 'flat'");
}

// Types of shader inputs and outputs (GLSL 1.30 sections 4.3.4 and 4.3.6; only floating point before)
void Parser::check_io_type(const Quals& q, const Type& t, const Token& nm) {
    if (sh.es3 && !builtin) es3_type(q, t, nm);
    if (sh.stage == Stage::kCompute && (q.q == Qual::kIn || q.q == Qual::kVarying)) error(nm, "compute shaders have no user-defined inputs and outputs");
    const bool ok_base = io_base_ok(t);
    if (vertex_arrays(sh.stage) && !q.io && !builtin && (q.q == Qual::kAttribute || (q.q == Qual::kVarying && (!sh.compat() || sh.stage == Stage::kTessCtrl))))
        error(nm, "geometry and tessellation shaders declare inputs and outputs with 'in' and 'out'");
    if (vertex_qual(q.q)) {
        if (!ok_base) error(nm, "inputs and outputs with a value per vertex must be arrays of numeric types");
        else if (!t.arr()) error(nm, "inputs and outputs with a value per vertex must be arrays");
    } else if (patch_qual(q.q)) {
        if (!ok_base) error(nm, "variables of the patch must be numeric");
    } else if (q.q == Qual::kAttribute) {
        if (sh.stage != Stage::kVertex) error(nm, "attributes are only allowed in vertex shaders");
        if (!ok_base || (t.arr() && !sh.v150()) || t.base == Base::kStruct) error(nm, "vertex shader inputs must be numeric scalars, vectors or matrices");
    } else if (q.q == Qual::kVarying) {
        if (!ok_base) error(nm, "varyings must be numeric scalars, vectors, matrices or arrays of these");
        // GLSL 1.30 asks for flat on the output; later versions and all implementations on the input instead
        else if ((t.integer() || (t.base == Base::kStruct && (has_base(sh, t, Base::kInt) || has_base(sh, t, Base::kUint)))) && q.interp != kSymFlat &&
                 sh.stage == Stage::kFragment && !builtin)
            error(nm, "integer fragment shader inputs must be qualified 'flat'");
    } else if (q.q == Qual::kFragOut) {
        if (!ok_base || t.cols > 1 || t.base == Base::kStruct) error(nm, "fragment shader outputs must be numeric scalars, vectors or arrays of these");
    }
}

// Binding, format and offset of an image or atomic counter
void Parser::opaque_uniform(const Quals& q, const Type& t, const Token& nm, Symbol& s) {
    if (t.base == Base::kImage) {
        const ImageFormat* f = q.format ? &kImageFormats[q.format - 1] : nullptr;
        const bool r32 = f && (f->gl == 0x822E || f->gl == 0x8235 || f->gl == 0x8236); // GL_R32F, GL_R32I, GL_R32UI
        if (sh.es3 && !f) error(nm, "images require a format layout qualifier");
        else if (sh.es3 && !r32 && !(q.mem & (kMemReadOnly | kMemWriteOnly))) error(nm, "images of formats other than r32f, r32i and r32ui must be readonly or writeonly");
        else if (!f && !(q.mem & kMemWriteOnly)) error(nm, "images without a format layout qualifier must be writeonly");
        if (f && f->base != t.ret) error(nm, "the format layout qualifier does not match the type of the image");
        if (f) s.format = f->gl;
        if (q.binding != kNone && uint64_t{q.binding} + t.count() > sh.opt.max_image_units) error(nm, "layout(binding) exceeds gl_MaxImageUnits");
        return;
    }
    if (q.binding == kNone) return error(nm, "atomic counters require layout(binding)");
    if (q.binding >= sh.opt.max_counter_bindings) return error(nm, "layout(binding) exceeds gl_MaxAtomicCounterBindings");
    if (counter_end.size() <= q.binding && !counter_end.resize(q.binding + 1)) return;
    if (q.offset != kNone) counter_end[q.binding] = q.offset;
    s.offset = counter_end[q.binding];
    if (s.offset % 4) return error(nm, "atomic counter offsets must be multiples of 4");
    if (uint64_t{s.offset} + uint64_t{t.count()} * 4 > sh.opt.max_counter_buffer_size) return error(nm, "atomic counter lies beyond GL_MAX_ATOMIC_COUNTER_BUFFER_SIZE");
    counter_end[q.binding] += t.count() * 4;
}

uint32_t Parser::declarator(const Quals& q, Type t, const Token& nm, bool local) {
    const uint32_t link_name = q.sub_type != kNone ? sub_name(nm.val) : nm.val;
    const char* name = sh.names.str(nm.val);
    t = array_suffix(t);
    if (t.err()) {
        if (accept(T::kAssign) && !is(T::kLBrace)) assignment();
        return kNone;
    }
    uint32_t init = kNone;
    Token eq = cur();
    if (accept(T::kAssign)) init = relaxed() && is(T::kLBrace) ? init_list(t) : assignment();
    if (!builtin && starts_with(name, "gl_")) {
        redeclare_builtin(q, t, nm, init);
        return kNone;
    }
    if (q.coord) error(nm, "fragment coordinate layout qualifiers only apply to gl_FragCoord");
    if (q.depth) error(nm, "depth layout qualifiers only apply to gl_FragDepth");
    if (const Ent* prev = lookup_local(nm.val)) {
        // An implicitly sized array may be redeclared with a size (GLSL 1.20 section 4.1.9)
        Symbol* ps = prev->kind == kEntVar ? &sh.syms[prev->id] : nullptr;
        Type nt = t;
        if (init != kNone && !erroneous(init) && nt.unsized() && ty(init).arr() && ty(init).length() > 0 && ty(init).elem() == nt.elem())
            nt = ty(init);
        if (ps && ps->type.unsized() && ps->qual == q.q && q.q == Qual::kNone && nt.arr() &&
            nt.elem() == ps->type.elem() && !(ps->flags & kSymDynIndex)) {
            if (nt.unsized()) return kNone; // repeated unsized declaration (as Mesa)
            if (ps->max_index >= nt.length()) {
                error(nm, "array redeclared smaller than an index already used");
                return kNone;
            }
            ps->type = nt;
            if (init != kNone && ty(init) != nt) {
                type_error(init, "cannot initialize variable of type", nt, " with ", &ty(init));
                init = kNone;
            }
            if (local && init != kNone)
                return node(NK::kExpr, mk(Base::kVoid), nm, node(NK::kAssign, nt, nm, node(NK::kVar, nt, nm, prev->id), init));
            if (local) return kNone;
            if (init != kNone) sh.inits.push(node(NK::kDecl, nt, nm, prev->id, init));
            return kNone;
        }
        Str m;
        m << "redefinition of '" << name << "'";
        error(nm, m.c_str());
        return kNone;
    }
    if (t.base == Base::kVoid) {
        error(nm, "variables cannot be declared void");
        return kNone;
    }
    if (init != kNone && erroneous(init)) init = kNone;
    if (init != kNone && t.unsized() && ty(init).arr() && ty(init).length() > 0 && ty(init).elem() == t.elem()) t = ty(init);
    // Desktop GLSL sizes local arrays implicitly from their constant indices; GLSL ES requires a size
    if (t.unsized() && ((local && sh.es) || (sh.es3 && !builtin) || q.q == Qual::kConst || init != kNone)) {
        error(nm, "array must be sized");
        t = t.with_length(1); // keep declaring to avoid follow-on errors
    }
    Qual qq = q.q;
    const bool io = qq == Qual::kAttribute || qq == Qual::kVarying || qq == Qual::kFragOut || vertex_qual(qq) || patch_qual(qq);
    const bool st_io = io || qq == Qual::kUniform || qq == Qual::kShared || qq == Qual::kIn;
    if (local && st_io) {
        error(nm, "storage qualifier not allowed for local variables");
        return kNone;
    }
    check_io_type(q, t, nm);
    if (vertex_qual(qq) && t.arr()) t = t.with_length(vertex_size(qq == Qual::kVertOut, t.length(), nm));
    const uint8_t comp = q.component != kNone ? check_component(q, t, nm) : kNoComp;
    const bool gout = qq == Qual::kVarying && sh.stage != Stage::kFragment;
    const uint8_t xfb = gout ? xfb_buffer(q, def_xfb) : 0, stream = gout ? stream_of(q) : 0;
    if (q.xfb_offset != kNone && t.unsized()) error(nm, "unsized arrays cannot be captured by transform feedback");
    if (q.binding != kNone) {
        if (!has_sampler(sh, t) || t.base == Base::kStruct) error(nm, "layout(binding) only applies to samplers, images, atomic counters and blocks");
        else if (t.base == Base::kSampler && uint64_t{q.binding} + t.count() > sh.opt.max_combined_texture_units) error(nm, "layout(binding) exceeds gl_MaxCombinedTextureImageUnits");
    }
    if (has_sampler(sh, t) && qq != Qual::kUniform && !builtin) {
        Str m;
        m << opaque_name(t) << "s must be uniforms or function parameters";
        error(nm, m.c_str());
    }
    if (q.format && t.base != Base::kImage) error(nm, "format layout qualifiers only apply to images");
    if (q.mem && t.base != Base::kImage) error(nm, "memory qualifiers only apply to images and shader storage blocks");
    if (qq == Qual::kShared && sh.stage != Stage::kCompute) {
        error(nm, "shared variables require a compute shader");
        return kNone;
    }
    if (qq == Qual::kShared && (init != kNone || t.unsized())) {
        error(nm, init != kNone ? "shared variables cannot be initialized" : "shared arrays must be sized");
        return kNone;
    }
    if (qq == Qual::kConst && init == kNone) {
        error(nm, "const variable requires an initializer");
        return kNone;
    }
    if (init != kNone && io) {
        error(eq, "shader inputs and outputs cannot be initialized");
        init = kNone;
    }
    if (init != kNone && qq == Qual::kUniform && (sh.es || sh.es3 || sh.version < 120)) {
        error(eq, "uniform initializers require GLSL 1.20");
        init = kNone;
    }
    bool constant = false;
    if (init != kNone) {
        if (can_conv(ty(init), t)) init = conv(init, t);
        if (ty(init) != t) {
            type_error(init, "cannot initialize variable of type", t, " with ", &ty(init));
            init = kNone;
        } else if (qq == Qual::kConst && local && relaxed() && !is_const(init)) {
            qq = Qual::kNone, constant = true; // a variable that cannot be written
        } else if ((qq == Qual::kConst || qq == Qual::kUniform) && !is_const(init)) {
            error(eq, "initializer must be a constant expression");
            init = kNone;
        } else if (!local && qq == Qual::kNone && !is_const(init) && !builtin) {
            if (sh.es || sh.es3) error(eq, "global initializers must be constant expressions in GLSL ES");
            else warn(eq, "non-constant global initializer evaluated at the start of main()");
        }
    }
    // Globals of the same stage share one definition across compilation units
    if (!local && !builtin)
        for (uint32_t g : sh.globals) {
            if (g >= unit_syms || sh.syms[g].name != link_name) continue;
            Symbol& ps = sh.syms[g];
            const bool sized = !t.unsized() && !ps.type.unsized();
            if (ps.block != kNone || ps.qual != qq || ps.sub != q.sub_type || t.elem() != ps.type.elem() || t.arr() != ps.type.arr() || (sized && t != ps.type) ||
                (t.arr() && t.length() > 0 && ps.max_index >= t.length())) {
                error(nm, "global variable declared with a different type in another shader of the stage");
                return kNone;
            }
            if (qq == Qual::kVarying && (q.aux() != (ps.flags & kSymAux) ||
                                         q.invariant != ((ps.flags & kSymInvariant) != 0))) {
                error(nm, q.sample || ps.flags & kSymSample ? "varying declared with mismatched sample qualifiers in another shader of the stage"
                              : q.centroid != ((ps.flags & kSymCentroid) != 0)
                              ? "varying declared with mismatched centroid qualifiers in another shader of the stage"
                              : "varying declared with mismatched invariant qualifiers in another shader of the stage");
                return kNone;
            }
            if (qq == Qual::kVarying && q.interp != (ps.flags & kSymInterp)) {
                error(nm, "varying declared with mismatched interpolation qualifiers in another shader of the stage");
                return kNone;
            }
            if (sh.es3 && qq == Qual::kUniform && decl_prec != ps.prec) {
                error(nm, "uniform declared with a different precision in another shader of the stage");
                return kNone;
            }
            if (init != kNone && (ps.value != kNone || ps.flags & kSymInitialized)) {
                // Repeated initializers must be constant expressions of equal value (GLSL 1.20 section 4.3, 4.20 clarification)
                uint32_t prev = ps.value;
                if (prev == kNone)
                    for (uint32_t d : sh.inits)
                        if (sh.nodes[d].a == g && is_const(sh.nodes[d].b)) prev = sh.nodes[sh.nodes[d].b].a;
                bool same = prev != kNone && is_const(init);
                for (uint32_t k = 0, n = same ? comps(sh, ps.type) : 0; k < n && same; ++k) same = sh.consts[prev + k] == cval(init, k);
                if (!same) error(eq, "global variable initialized differently or non-constantly in more than one shader of the stage");
                else declare(nm.val, kEntVar, g);
                return kNone;
            }
            if (q.loc != kNone && ps.loc != kNone && (q.loc != ps.loc || (q.index != kNone ? q.index : 0) != ps.index)) {
                error(nm, "explicit locations differ between shaders of the stage");
                return kNone;
            }
            if (q.binding != kNone && ps.binding != kNone && q.binding != ps.binding) {
                error(nm, "explicit bindings differ between shaders of the stage");
                return kNone;
            }
            if (t.base == Base::kImage || t.base == Base::kAtomic) {
                Symbol now;
                opaque_uniform(q, t, nm, now);
                if (now.format != ps.format || now.offset != ps.offset || q.mem != ps.mem) {
                    error(nm, "image or atomic counter declared with different qualifiers in another shader of the stage");
                    return kNone;
                }
            }
            if (stream != ps.stream) {
                error(nm, "output declared with different vertex streams in another shader of the stage");
                return kNone;
            }
            if (comp != kNoComp && ps.comp != kNoComp && comp != ps.comp) {
                error(nm, "explicit components differ between shaders of the stage");
                return kNone;
            }
            if (q.xfb_offset != kNone && ps.xfb_offset != kNone && (q.xfb_offset != ps.xfb_offset || xfb != ps.xfb_buffer)) {
                error(nm, "places in transform feedback buffers differ between shaders of the stage");
                return kNone;
            }
            if (q.xfb_offset != kNone) ps.xfb_offset = q.xfb_offset, ps.xfb_buffer = xfb;
            if (comp != kNoComp) ps.comp = comp;
            if (q.binding != kNone) ps.binding = q.binding;
            if (q.loc != kNone) ps.loc = q.loc, ps.index = static_cast<uint8_t>(q.index != kNone ? q.index : 0);
            if (ps.type.unsized() && t.arr() && t.length() > 0) ps.type = t;
            if (q.invariant) ps.flags |= kSymInvariant;
            declare(nm.val, kEntVar, g);
            if (init == kNone) return kNone;
            if (qq == Qual::kConst || qq == Qual::kUniform) ps.value = sh.nodes[init].a;
            else sh.inits.push(node(NK::kDecl, ps.type, nm, g, init));
            ps.flags |= kSymInitialized;
            return kNone;
        }
    Symbol s;
    s.name = link_name, s.type = t, s.qual = qq, s.line = nm.line, s.sub = q.sub_type;
    if (init != kNone && !local) s.flags |= kSymInitialized;
    if (q.invariant) s.flags |= kSymInvariant;
    s.flags |= q.interp | q.aux();
    if (constant) s.flags |= kSymReadOnly;
    s.binding = q.binding, s.mem = q.mem, s.prec = decl_prec;
    if (qq == Qual::kUniform && (t.base == Base::kImage || t.base == Base::kAtomic)) opaque_uniform(q, t, nm, s);
    s.comp = comp, s.xfb_offset = q.xfb_offset, s.xfb_buffer = xfb, s.stream = stream;
    if (q.loc != kNone) s.loc = q.loc, s.index = static_cast<uint8_t>(q.index != kNone ? q.index : 0);
    if (!local) s.flags |= kSymGlobal;
    if (init != kNone && (qq == Qual::kConst || qq == Qual::kUniform)) s.value = sh.nodes[init].a;
    sh.syms.push(s);
    const uint32_t sid = static_cast<uint32_t>(sh.syms.size() - 1);
    declare(nm.val, kEntVar, sid);
    if (!local) sh.globals.push(sid);
    if (qq == Qual::kConst || qq == Qual::kUniform) return kNone;
    if (local) return node(NK::kDecl, t, nm, sid, init);
    if (init != kNone) sh.inits.push(node(NK::kDecl, t, nm, sid, init));
    return kNone;
}

uint32_t Parser::declaration(const Quals& q, const Type& t, uint8_t prec, const Token& at) {
    Vec<uint32_t> stmts;
    if (accept(T::kSemi)) {
        if (t.base == Base::kAtomic && q.q == Qual::kUniform && q.offset != kNone) { // where the counters of the binding go on
            Symbol s;
            opaque_uniform(q, mk(Base::kAtomic), at, s);
            if (q.binding < counter_end.size()) counter_end[q.binding] = q.offset;
            return kNone;
        }
        if (t.base != Base::kStruct) warn(at, "empty declaration");
        return kNone;
    }
    decl_prec = check_prec(t, prec ? prec : q.prec, at);
    do {
        const Token nm = cur();
        if (!expect(T::kIdent, "expected identifier in declaration")) return kNone;
        const uint32_t d = declarator(q, t, nm, !global());
        if (d != kNone) stmts.push(d);
    } while (accept(T::kComma));
    expect(T::kSemi, "expected ';' after declaration");
    if (stmts.empty()) return kNone;
    if (stmts.size() == 1) return stmts[0];
    return node(NK::kBlock, mk(Base::kVoid), at, kNone, list(stmts), static_cast<uint32_t>(stmts.size()));
}

// Name for the linker: a stage's subroutine types and uniforms are not seen by other stages or as other names
uint32_t Parser::sub_name(uint32_t name) {
    Str s;
    s << "subroutine " << static_cast<uint32_t>(sh.stage) << ' ' << sh.names.str(name);
    return sh.names.intern(s.v.data(), s.v.size());
}

// subroutine(type, ...), up to the closing parenthesis
bool Parser::subroutine_types(Quals& q) {
    advance(), advance();
    Vec<uint32_t> types;
    for (;; advance()) {
        const Token t = cur();
        if (!is(T::kIdent)) return syntax("expected the name of a subroutine type"), false;
        const Ent* e = lookup(t.val);
        if (!e || e->kind != kEntSubType) {
            Str m;
            m << "'" << sh.names.str(t.val) << "' is not a subroutine type";
            return error(t, m.c_str()), false;
        }
        types.push(e->id);
        advance();
        if (is(T::kRParen)) break;
        if (!is(T::kComma)) return syntax("expected ',' or ')' after a subroutine type"), false;
    }
    q.sub_types = list(types), q.nsub = static_cast<uint32_t>(types.size());
    return true;
}

// Declaration with 'subroutine': of a type, of a function of such types or of a uniform
void Parser::subroutine(Quals& q, const Token& at) {
    const bool uni = q.q == Qual::kUniform && !q.nsub;
    if ((q.q != Qual::kNone && !uni) || q.invariant || q.precise || q.aux() || q.interp || q.prec || q.mem || q.packing != Packing::kNone || q.major ||
        q.binding != kNone || q.offset != kNone || q.align != kNone)
        error(at, "qualifier not allowed with 'subroutine'");
    if (uni) {
        const Ent* e = is(T::kIdent) ? lookup(cur().val) : nullptr;
        if (!e || e->kind != kEntSubType) return syntax("expected the name of a subroutine type");
        q.sub_type = e->id;
        advance();
        declaration(q, mk(Base::kUint), false, at);
        return;
    }
    uint8_t prec = 0;
    const Type t = parse_type(prec);
    if (dead || t.err()) return syntax("expected a function after 'subroutine'");
    const Token name = cur();
    if (!is(T::kIdent) || la(1).kind != T::kLParen) return syntax("expected a function after 'subroutine'");
    if (!q.nsub && q.layout) error(at, "layout qualifiers do not apply to subroutine types");
    advance();
    check_prec(t, prec, at);
    function(t, name, &q);
}

// A function must match its subroutine types exactly
void Parser::check_subroutine(uint32_t fid, const Token& at) {
    const Function& fn = sh.fns[fid];
    for (uint32_t k = 0; k < fn.nsub; ++k) {
        const Function& t = sh.fns[sh.lists[fn.sub + k]];
        bool same = t.ret == fn.ret && t.nparams == fn.nparams + 1;
        for (uint32_t i = 0; i < fn.nparams && same; ++i) {
            const Symbol &a = sh.syms[sh.lists[fn.params + i]], &b = sh.syms[sh.lists[t.params + i + 1]];
            same = a.type == b.type && a.qual == b.qual && (a.flags & kSymReadOnly) == (b.flags & kSymReadOnly);
        }
        if (!same) error(at, "function does not match its subroutine type");
    }
}

// Subroutine indices, and the bodies of subroutine types: a call of the function with the index in the first parameter
void Parser::subroutine_bodies() {
    const uint32_t nf = static_cast<uint32_t>(sh.fns.size());
    Vec<uint8_t> taken;
    for (uint32_t f = 0; f < nf; ++f) {
        const Function& fn = sh.fns[f];
        if (!fn.nsub) continue;
        bool other = false, twice = fn.index != kNone && fn.index < taken.size() && taken[fn.index];
        for (uint32_t g = 0; g < nf; ++g) other |= g != f && sh.fns[g].name == fn.name;
        if (other) error_at(0, fn.line, 1, "functions with subroutine types cannot be overloaded");
        if (twice) error_at(0, fn.line, 1, "layout(index) given to more than one subroutine");
        if (fn.index != kNone && (fn.index < taken.size() || taken.resize(fn.index + 1))) taken[fn.index] = 1;
    }
    uint32_t next = 0;
    for (uint32_t f = 0; f < nf; ++f) {
        if (!sh.fns[f].nsub || sh.fns[f].index != kNone) continue;
        while (next < taken.size() && taken[next]) ++next;
        if (next >= sh.opt.max_subroutines) return error_at(0, sh.fns[f].line, 1, "too many subroutines");
        sh.fns[f].index = next++;
    }
    for (uint32_t t = 0; t < nf && !failed; ++t) {
        if (!(sh.fns[t].flags & kFnSubType)) continue;
        Token at{};
        at.line = sh.fns[t].line;
        const Type ret = sh.fns[t].ret;
        const uint32_t np = sh.fns[t].nparams;
        Vec<uint32_t> fit, stmts;
        for (uint32_t f = 0; f < nf; ++f)
            for (uint32_t k = 0; k < sh.fns[f].nsub; ++k)
                if (sh.lists[sh.fns[f].sub + k] == t) {
                    fit.push(f);
                    break;
                }
        if (fit.empty()) continue;
        auto param = [&](uint32_t i) {
            Symbol& s = sh.syms[sh.lists[sh.fns[t].params + i]];
            s.flags |= s.qual == Qual::kIn ? kSymUsed : kSymUsed | kSymWritten;
            return node(NK::kVar, s.type, at, sh.lists[sh.fns[t].params + i]);
        };
        uint32_t result = kNone;
        if (fit.size() > 1 && ret.base != Base::kVoid) {
            Symbol s;
            s.name = sh.names.intern("subroutine result", 17), s.type = ret, s.line = at.line;
            sh.syms.push(s);
            result = static_cast<uint32_t>(sh.syms.size() - 1);
            stmts.push(node(NK::kDecl, ret, at, result));
        }
        for (uint32_t f : fit) {
            Vec<uint32_t> args;
            for (uint32_t i = 1; i < np; ++i) args.push(param(i));
            uint32_t n = node(NK::kCall, ret, at, f, list(args), np - 1);
            sh.edges.push({t, f});
            if (result != kNone) n = node(NK::kAssign, ret, at, node(NK::kVar, ret, at, result), n);
            if (fit.size() == 1) {
                stmts.push(ret.base == Base::kVoid ? node(NK::kExpr, mk(Base::kVoid), at, n) : node(NK::kReturn, mk(Base::kVoid), at, n));
                break;
            }
            const uint32_t now = node(NK::kBinary, mk(Base::kBool), at, param(0), cnode(mk(Base::kUint), &sh.fns[f].index, 1, at), kNone, kNone, kEq);
            stmts.push(node(NK::kIf, mk(Base::kVoid), at, now, node(NK::kExpr, mk(Base::kVoid), at, n)));
        }
        if (result != kNone) stmts.push(node(NK::kReturn, mk(Base::kVoid), at, node(NK::kVar, ret, at, result)));
        sh.fns[t].body = node(NK::kBlock, mk(Base::kVoid), at, kNone, list(stmts), static_cast<uint32_t>(stmts.size()));
        sh.fns[t].flags |= kFnDefined;
    }
}

// sub: declared with 'subroutine', without types in front of it a subroutine type itself
void Parser::function(const Type& ret, const Token& name, const Quals* sub) {
    const bool type = sub && !sub->nsub;
    const uint32_t link_name = type ? sub_name(name.val) : name.val;
    advance(); // '('
    const char* nm = sh.names.str(name.val);
    if (!builtin && starts_with(nm, "gl_")) error(name, "identifiers starting with 'gl_' are reserved");
    if ((sh.es || sh.es3) && is_builtin_fn(sh, nm)) error(name, "built-in functions cannot be redefined in GLSL ES");
    if (const Ent* e = lookup(name.val); e && (type ? e->kind != kEntSubType : e->kind != kEntFn && (e->kind != kEntVar || !fn_namespace()))) {
        Str m;
        m << "'" << nm << "' redeclared as a " << (type ? "subroutine type" : "function");
        error(name, m.c_str());
    }
    if (ret.arr() && (sh.es || sh.version < 120)) error(name, "array return types require GLSL 1.20");
    if (ret.unsized()) error(name, "function return arrays must be sized");
    if (has_sampler(sh, ret)) error(name, "functions cannot return samplers, images or atomic counters");
    bool declared = false;
    for (uint32_t i = marks.size() > 1 ? marks[1] : 0; i < ents.size(); ++i)
        if (ents[i].name == name.val && ents[i].kind == kEntFn) declared = true;
    if (!declared && !type) declare(name.val, kEntFn, kNone);
    push_scope();
    Vec<uint32_t> params;
    if (type) {
        Symbol s;
        s.name = sh.names.intern("subroutine index", 16), s.type = mk(Base::kUint), s.qual = Qual::kIn, s.flags = kSymParam, s.line = name.line;
        sh.syms.push(s), params.push(static_cast<uint32_t>(sh.syms.size() - 1));
    }
    if (is(T::kVoid) && la(1).kind == T::kRParen) advance();
    while (!is(T::kRParen) && !dead) {
        Quals q;
        Token qt = cur();
        if (accept(T::kPrecise)) q.precise = true, sh.flags |= kShPrecise;
        for (;; advance()) {
            const uint8_t prec = any_order() ? prec_qual(cur().kind) : 0;
            if (is(T::kConst)) {
                if (q.konst || (q.q != Qual::kNone && !any_order())) break;
                q.konst = true;
            } else if (is(T::kIn) || is(T::kOut) || is(T::kInout)) {
                if (q.q != Qual::kNone) break;
                qt = cur(), q.q = is(T::kIn) ? Qual::kIn : is(T::kOut) ? Qual::kOut : Qual::kInout;
            } else if (prec && !q.prec) {
                q.prec = prec;
            } else if (relaxed() && is(T::kPrecise) && !q.precise) {
                q.precise = true, sh.flags |= kShPrecise;
            } else if (const uint8_t m = mem_qual(cur().kind)) {
                q.mem |= m;
            } else {
                break;
            }
        }
        if (q.q == Qual::kNone) q.q = Qual::kIn;
        if (q.konst && q.q != Qual::kIn) error(qt, "const parameters must be 'in'");
        uint8_t prec = 0;
        const Token tt = cur();
        Type t = parse_type(prec);
        if (t.err()) break;
        if (t.base == Base::kVoid) error(tt, "parameters cannot be void");
        Token pn = cur();
        uint32_t pname = kNone;
        if (is(T::kIdent)) pname = cur().val, advance();
        t = array_suffix(t);
        if (t.unsized()) error(tt, "array parameters must be sized");
        // GLSL 1.10 section 5.8: arrays are not l-values
        if (t.arr() && q.q != Qual::kIn && !sh.es && sh.version < 120) error(qt, "arrays cannot be out or inout parameters before GLSL 1.20");
        if (has_sampler(sh, t) && q.q != Qual::kIn) error(qt, "sampler, image and atomic counter parameters must be 'in'");
        if (q.mem && t.base != Base::kImage) error(qt, "memory qualifiers only apply to images");
        check_prec(t, prec ? prec : q.prec, tt);
        Symbol s;
        s.name = pname != kNone ? pname : sh.names.intern("", 0);
        s.type = t, s.qual = q.q, s.flags = kSymParam, s.line = pn.line, s.mem = q.mem;
        if (q.konst) s.flags |= kSymReadOnly;
        sh.syms.push(s);
        const uint32_t sid = static_cast<uint32_t>(sh.syms.size() - 1);
        params.push(sid);
        if (pname != kNone) {
            if (lookup_local(pname)) error(pn, "duplicate parameter name");
            declare(pname, kEntVar, sid);
        }
        if (!accept(T::kComma)) break;
    }
    if (!expect(T::kRParen, "expected ')' after parameters")) {
        pop_scope();
        return;
    }
    // Match an earlier declaration with the same parameter types
    uint32_t fid = kNone;
    for (uint32_t f = 0; f < sh.fns.size(); ++f) {
        const Function& fn = sh.fns[f];
        if (fn.name != link_name) continue;
        bool same = fn.nparams == params.size();
        for (uint32_t i = 0; i < fn.nparams && same; ++i) same = sh.syms[sh.lists[fn.params + i]].type == sh.syms[params[i]].type;
        if (!same && type) error(name, "subroutine type redeclared with different parameters");
        if (!same) continue;
        fid = f;
        if (fn.ret != ret) error(name, "function redeclared with a different return type");
        // Parameter qualifiers including const must match the prototype (GLSL 1.10 section 6.1)
        for (uint32_t i = 0; i < fn.nparams; ++i) {
            const Symbol& a = sh.syms[sh.lists[fn.params + i]];
            const Symbol& b = sh.syms[params[i]];
            if (a.qual != b.qual || (a.flags & kSymReadOnly) != (b.flags & kSymReadOnly)) {
                error(name, "function redeclared with different parameter qualifiers");
                break;
            }
        }
        break;
    }
    const bool body = is(T::kLBrace);
    nm = sh.names.str(name.val); // new names may have moved it
    if (fid == kNone) {
        Function fn;
        fn.name = link_name, fn.ret = ret, fn.line = name.line, fn.flags = type ? kFnSubType : 0;
        fn.params = list(params), fn.nparams = static_cast<uint32_t>(params.size());
        sh.fns.push(fn);
        fid = static_cast<uint32_t>(sh.fns.size() - 1);
    }
    sh.fns[fid].flags |= kFnVisible;
    if (str_eq(nm, "main") && !builtin) {
        if (ret.base != Base::kVoid || ret.arr() || !params.empty()) error(name, "main() must be 'void main()'");
        sh.main = fid;
    }
    if (!body || type || cur_fn != kNone) {
        if (body && !type) error(name, "function definitions are not allowed inside functions");
        if (sub && !type) error(name, "only the definition of a function may name its subroutine types");
        expect(T::kSemi, type ? "expected ';' after a subroutine type" : "expected ';' or function body");
        pop_scope();
        if (type && !lookup(name.val)) declare(name.val, kEntSubType, fid);
        return;
    }
    if (sh.fns[fid].flags & kFnDefined) {
        Str m;
        m << "redefinition of function '" << nm << "'";
        error(name, m.c_str());
    }
    for (uint32_t sid : params)
        if (sh.syms[sid].name == sh.names.intern("", 0)) error(name, "function definition parameters must be named");
    sh.fns[fid].params = list(params);
    sh.fns[fid].flags |= kFnDefined;
    if (sub) sh.fns[fid].sub = sub->sub_types, sh.fns[fid].nsub = sub->nsub, sh.fns[fid].index = sub->index, check_subroutine(fid, name);
    const uint32_t saved = cur_fn;
    cur_fn = fid, saw_return = false;
    const uint32_t b = compound(false);
    cur_fn = saved;
    if (ret.base != Base::kVoid && !saw_return && !builtin) {
        Str m;
        m << "function '" << nm << "' has a non-void return type but no return statement";
        error(name, m.c_str());
    }
    sh.fns[fid].body = b;
    pop_scope();
}

// Global declaration or function
void Parser::external() {
    const Token at = cur();
    if (is(T::kSemi)) {
        advance();
        return;
    }
    if (is(T::kPrecision)) {
        precision_stmt();
        return;
    }
    if (is(T::kInvariant) && la(1).kind == T::kIdent) {
        invariant_stmt();
        return;
    }
    if (is(T::kPrecise) && la(1).kind == T::kIdent && !type_start(1)) return precise_stmt();
    Quals q;
    if (!parse_quals(q)) {
        while (!is(T::kSemi) && !is(T::kEof)) advance();
        advance();
        return;
    }
    if (q.sub) return subroutine(q, at);
    if (q.io && (sh.v150() || builtin) && !sh.es3 && is(T::kIdent) && la(1).kind == T::kLBrace) {
        if (q.q == Qual::kVarying || vertex_qual(q.q) || patch_qual(q.q)) return io_block(q);
        error(at, q.q == Qual::kAttribute ? "vertex shader inputs cannot be interface blocks" : "fragment shader outputs cannot be interface blocks");
    }
    const bool buf = q.q == Qual::kBuffer;
    if ((q.q == Qual::kUniform && ext[kExtUbo]) || buf) {
        if (is(T::kIdent) && la(1).kind == T::kLBrace) {
            uniform_block(q);
            return;
        }
        if ((q.packing != Packing::kNone || q.major) && is(T::kSemi)) {
            advance();
            if (q.binding != kNone || q.offset != kNone || q.align != kNone || q.mem) error(at, "only packing and matrix layouts can be set for all blocks");
            if (q.packing != Packing::kNone) def_packing[buf] = q.packing;
            if (q.major) def_major[buf] = q.major;
            return;
        }
        if (buf) {
            error(at, "buffer variables must be members of a shader storage block");
            while (!is(T::kSemi) && !is(T::kEof)) advance();
            advance();
            return;
        }
    }
    if (q.layout && is(T::kSemi)) {
        advance();
        if (q.q == Qual::kUniform && ext[kExtCounters] && (q.binding != kNone || q.offset != kNone)) return; // names no type to apply to
        return stage_layout(q);
    }
    if (q.packing != Packing::kNone || q.major) error(at, "block layout qualifiers require a uniform block");
    uint8_t prec = 0;
    const Type t = parse_type(prec);
    if ((q.offset != kNone && t.base != Base::kAtomic) || q.align != kNone) error(at, "layout(offset) and layout(align) require a block");
    if (dead || t.err()) {
        if (!dead) {
            while (!is(T::kSemi) && !is(T::kEof)) advance();
            advance();
        }
        return;
    }
    if (is(T::kIdent) && la(1).kind == T::kLParen) {
        if (q.q != Qual::kNone || q.invariant || q.precise || q.aux() || q.interp) error(at, "qualifiers are not allowed on functions");
        const Token name = cur();
        advance();
        check_prec(t, prec, at);
        function(t, name);
        return;
    }
    declaration(q, t, prec, at);
}

bool Parser::stmt_is_decl() const {
    switch (cur().kind) {
    case T::kConst: case T::kAttribute: case T::kUniform: case T::kVarying: case T::kInvariant: case T::kCentroid:
    case T::kStruct: case T::kLowp: case T::kMediump: case T::kHighp:
    case T::kFlat: case T::kSmooth: case T::kNoPerspective: case T::kIn: case T::kOut: case T::kInout:
    case T::kBuffer: case T::kShared: case T::kCoherent: case T::kVolatile: case T::kRestrict: case T::kReadOnly: case T::kWriteOnly: case T::kPatch:
    case T::kSample: case T::kPrecise:
        return true;
    case T::kTypeName:
    case T::kIdent: {
        if (!type_start()) return false;
        size_t k = 1;
        while (la(k).kind == T::kLBracket) { // one group per dimension
            int depth = 0;
            for (;; ++k) {
                const T kk = la(k).kind;
                if (kk == T::kEof) return false;
                if (kk == T::kLBracket) ++depth;
                if (kk == T::kRBracket && --depth == 0) break;
            }
            ++k;
        }
        return la(k).kind == T::kIdent;
    }
    default: return false;
    }
}

uint32_t Parser::simple_or_decl() {
    const Token at = cur();
    if (is(T::kPrecise) && la(1).kind == T::kIdent && !type_start(1)) return precise_stmt(), kNone;
    if (stmt_is_decl()) {
        Quals q;
        if (!parse_quals(q)) {
            while (!is(T::kSemi) && !is(T::kRBrace) && !is(T::kEof)) advance();
            return kNone;
        }
        if (q.q != Qual::kNone && q.q != Qual::kConst) {
            error(at, "storage qualifier not allowed for local variables");
            q.q = Qual::kNone;
        }
        uint8_t prec = 0;
        const Type t = parse_type(prec);
        if (t.err()) return kNone;
        // GLSL 1.10 accepts function prototypes in function bodies; GLSL 1.20 section 6.1 moves them to global scope
        if (is(T::kIdent) && la(1).kind == T::kLParen) {
            if (sh.es || sh.version >= 120) error(at, "function prototypes are only allowed at global scope");
            const Token name = cur();
            advance();
            function(t, name);
            return kNone;
        }
        return declaration(q, t, prec, at);
    }
    const uint32_t e = expr();
    expect(T::kSemi, "expected ';' after expression");
    return node(NK::kExpr, mk(Base::kVoid), at, e);
}

// Loop / if condition: expression or "type name = initializer"
uint32_t Parser::condition() {
    const Token at = cur();
    if (type_start() && !(la(1).kind == T::kLParen) && !(la(1).kind == T::kLBracket)) {
        uint8_t prec = 0;
        const Type t = parse_type(prec, false);
        const Token nm = cur();
        if (!expect(T::kIdent, "expected identifier in condition declaration")) return err_node(at);
        if (!is(T::kAssign)) {
            syntax("expected '=' in condition declaration");
            return err_node(at);
        }
        Quals q;
        const uint32_t d = declarator(q, t, nm, true);
        if (d == kNone) return err_node(at);
        if (t != mk(Base::kBool)) error(nm, "condition must be a boolean scalar");
        return d;
    }
    const uint32_t e = expr();
    if (!erroneous(e) && ty(e) != mk(Base::kBool)) type_error(e, "condition must be a boolean scalar, found", ty(e));
    return e;
}

uint32_t Parser::compound(bool new_scope) {
    const Token at = cur();
    if (!expect(T::kLBrace, "expected '{'")) return kNone;
    if (new_scope) push_scope();
    Vec<uint32_t> stmts;
    while (!is(T::kRBrace) && !is(T::kEof) && !dead) {
        const uint32_t s = statement();
        if (s != kNone) stmts.push(s);
    }
    expect(T::kRBrace, "expected '}'");
    if (new_scope) pop_scope();
    return node(NK::kBlock, mk(Base::kVoid), at, kNone, list(stmts), static_cast<uint32_t>(stmts.size()));
}

// switch (init) { labels and statements } (GLSL 1.30 section 6.2); labels nested in other statements are errors
uint32_t Parser::switch_stmt() {
    const Token at = cur();
    advance();
    if (!expect(T::kLParen, "expected '(' after 'switch'")) return kNone;
    uint32_t sel = expr();
    if (!erroneous(sel) && (!ty(sel).integer() || !ty(sel).scalar()))
        type_error(sel, "switch expression must be an integer scalar, found", ty(sel));
    expect(T::kRParen, "expected ')'");
    if (!expect(T::kLBrace, "expected '{' after the switch expression")) return kNone;
    push_scope();
    ++switches;
    Vec<uint32_t> items, labels;
    bool dflt = false, label_last = false;
    while (!is(T::kRBrace) && !is(T::kEof) && !dead) {
        const Token lt = cur();
        if (accept(T::kCase)) {
            uint32_t v = conditional();
            expect(T::kColon, "expected ':' after case label");
            if (dead) break;
            label_last = true;
            if (erroneous(v) || erroneous(sel)) continue;
            if (can_conv(ty(v), ty(sel))) v = conv(v, ty(sel));
            else if (ty(v).integer() && can_conv(ty(sel), ty(v))) sel = conv(sel, ty(v));
            if (!is_const(v) || ty(v) != ty(sel)) {
                error(lt, "case label must be a constant expression of the type of the switch expression");
                continue;
            }
            for (uint32_t l : labels)
                if (cval(l) == cval(v)) error(lt, "duplicate case label");
            labels.push(v);
            items.push(node(NK::kCase, mk(Base::kVoid), lt, v));
        } else if (accept(T::kDefault)) {
            expect(T::kColon, "expected ':' after 'default'");
            if (dflt) error(lt, "more than one default label");
            dflt = label_last = true;
            items.push(node(NK::kCase, mk(Base::kVoid), lt));
        } else {
            if (items.empty() && !label_last) error(lt, "statement before the first label of a switch");
            const uint32_t s = statement();
            label_last = false;
            if (s != kNone) items.push(s);
        }
    }
    if (label_last) error(cur(), "label without a statement at the end of a switch");
    expect(T::kRBrace, "expected '}'");
    --switches;
    pop_scope();
    return node(NK::kSwitch, mk(Base::kVoid), at, sel, list(items), static_cast<uint32_t>(items.size()));
}

uint32_t Parser::statement(bool new_scope) {
    DepthGuard dg(*this);
    if (!dg.ok) return kNone;
    const Token at = cur();
    switch (at.kind) {
    case T::kLBrace: return compound(new_scope);
    case T::kSemi: advance(); return kNone;
    case T::kPragma:
        error(at, "#pragma debug and optimize can only be used outside function definitions");
        advance();
        return kNone;
    case T::kPrecision: precision_stmt(); return kNone;
    case T::kIf: {
        advance();
        if (!expect(T::kLParen, "expected '(' after 'if'")) return kNone;
        const uint32_t c = expr();
        if (!erroneous(c) && ty(c) != mk(Base::kBool)) type_error(c, "if condition must be a boolean scalar, found", ty(c));
        expect(T::kRParen, "expected ')'");
        ++ifs;
        push_scope();
        const uint32_t th = statement(false);
        pop_scope();
        uint32_t el = kNone;
        if (accept(T::kElse)) {
            push_scope();
            el = statement(false);
            pop_scope();
        }
        --ifs;
        return node(NK::kIf, mk(Base::kVoid), at, c, th, el);
    }
    case T::kWhile: {
        advance();
        if (!expect(T::kLParen, "expected '(' after 'while'")) return kNone;
        push_scope();
        const uint32_t c = condition();
        expect(T::kRParen, "expected ')'");
        ++loops;
        const uint32_t body = statement(false);
        --loops;
        pop_scope();
        return node(NK::kFor, mk(Base::kVoid), at, kNone, c, kNone, body);
    }
    case T::kDo: {
        advance();
        ++loops;
        push_scope();
        const uint32_t body = statement(false);
        pop_scope();
        --loops;
        if (!expect(T::kWhile, "expected 'while' after do body") || !expect(T::kLParen, "expected '('")) return kNone;
        const uint32_t c = expr();
        if (!erroneous(c) && ty(c) != mk(Base::kBool)) type_error(c, "loop condition must be a boolean scalar, found", ty(c));
        expect(T::kRParen, "expected ')'");
        expect(T::kSemi, "expected ';' after do-while");
        return node(NK::kDo, mk(Base::kVoid), at, body, c);
    }
    case T::kFor: {
        advance();
        if (!expect(T::kLParen, "expected '(' after 'for'")) return kNone;
        push_scope();
        uint32_t init = kNone, c = kNone, step = kNone;
        if (!accept(T::kSemi)) init = simple_or_decl();
        if (!is(T::kSemi)) c = condition();
        expect(T::kSemi, "expected ';' in for statement");
        if (!is(T::kRParen)) step = expr();
        expect(T::kRParen, "expected ')' after for statement header");
        ++loops;
        const uint32_t body = is(T::kLBrace) ? compound(false) : statement(false);
        --loops;
        pop_scope();
        return node(NK::kFor, mk(Base::kVoid), at, init, c, step, body);
    }
    case T::kBreak:
    case T::kContinue:
        advance();
        if (!loops && (at.kind == T::kContinue || !switches))
            error(at, at.kind == T::kBreak ? "'break' outside of a loop or switch" : "'continue' outside of a loop");
        expect(T::kSemi, "expected ';'");
        return node(at.kind == T::kBreak ? NK::kBreak : NK::kCont, mk(Base::kVoid), at);
    case T::kDiscard:
        advance();
        if (sh.stage != Stage::kFragment) error(at, "'discard' is only allowed in fragment shaders");
        sh.flags |= kShDiscard;
        expect(T::kSemi, "expected ';'");
        return node(NK::kDiscard, mk(Base::kVoid), at);
    case T::kReturn: {
        advance();
        uint32_t v = kNone;
        const Type rt = cur_fn != kNone ? sh.fns[cur_fn].ret : mk(Base::kVoid);
        if (!is(T::kSemi)) {
            v = expr();
            if (!erroneous(v)) {
                if (rt.base == Base::kVoid) error(at, "void function cannot return a value");
                else {
                    // Implicit conversions apply to return values from GLSL 4.20 on
                    if (relaxed() && can_conv(ty(v), rt)) v = conv(v, rt);
                    if (ty(v) != rt) type_error(v, "return type", ty(v), " does not match function return type ", &rt);
                }
            }
        } else if (rt.base != Base::kVoid) {
            error(at, "non-void function must return a value");
        }
        expect(T::kSemi, "expected ';' after return");
        saw_return = true;
        return node(NK::kReturn, mk(Base::kVoid), at, v);
    }
    case T::kSwitch: return switch_stmt();
    case T::kCase:
    case T::kDefault: syntax("label outside of the statement list of a switch"); return kNone;
    case T::kReserved:
        syntax("reserved keyword");
        return kNone;
    default: break;
    }
    return simple_or_decl();
}

void Parser::run(bool prelude) {
    builtin = prelude;
    p = start;
    dead = false;
    const uint32_t first = static_cast<uint32_t>(sh.nodes.size());
    while (!is(T::kEof) && !dead) {
        if (accept(T::kPragma)) continue;
        if (is(T::kReserved)) {
            syntax("reserved keyword");
            break;
        }
        external();
    }
    if (!prelude && ext[kExtSsbo]) check_reads(first);
}

// Calls to a prototype no unit defines bind to the one definition reachable by implicit conversions
// of its parameters (GLSL 1.20 section 6.1, link-time resolution across compilation units)
void Parser::resolve_prototypes() {
    const uint32_t nf = static_cast<uint32_t>(sh.fns.size());
    Vec<uint32_t> to;
    to.resize(nf);
    bool any = false;
    for (uint32_t f = 0; f < nf; ++f) {
        to[f] = kNone;
        const Function& a = sh.fns[f];
        if (a.body != kNone || !allow_conv()) continue;
        Vec<uint32_t> found;
        for (uint32_t g = 0; g < nf; ++g) {
            const Function& b = sh.fns[g];
            if (b.body == kNone || b.name != a.name || b.nparams != a.nparams || b.ret != a.ret) continue;
            bool ok = true;
            for (uint32_t i = 0; i < a.nparams && ok; ++i) {
                const Symbol& pa = sh.syms[sh.lists[a.params + i]];
                const Symbol& pb = sh.syms[sh.lists[b.params + i]];
                ok = pa.qual == pb.qual && (pa.type == pb.type || (pa.qual == Qual::kIn && can_conv(pa.type, pb.type)) ||
                                            (pa.qual == Qual::kOut && can_conv(pb.type, pa.type)));
            }
            if (ok) found.push(g);
        }
        auto exact = [&](uint32_t g, uint32_t i) { return sh.syms[sh.lists[sh.fns[g].params + i]].type == sh.syms[sh.lists[a.params + i]].type; };
        if (const uint32_t g = best_of(found, a.nparams, exact); g != kNone) to[f] = g, any = true;
    }
    if (!any) return;
    for (uint32_t i = 0, nn = static_cast<uint32_t>(sh.nodes.size()); i < nn; ++i) {
        if (sh.nodes[i].kind != NK::kCall || to[sh.nodes[i].a] == kNone) continue;
        const uint32_t g = to[sh.nodes[i].a];
        sh.nodes[i].a = g;
        for (uint32_t k = 0; k < sh.nodes[i].c; ++k) {
            const Symbol& pb = sh.syms[sh.lists[sh.fns[g].params + k]];
            const uint32_t li = sh.nodes[i].b + k;
            // out parameters convert on write-back in lowering
            if (pb.qual == Qual::kIn) {
                const uint32_t c = conv(sh.lists[li], pb.type);
                sh.lists[li] = c;
            }
        }
    }
    for (Edge& e : sh.edges)
        if (to[e.to] != kNone) e.to = to[e.to];
}

// Recursion detection and transitive global-write flags
void Parser::finish() {
    subroutine_bodies();
    resolve_prototypes();
    const uint32_t nf = static_cast<uint32_t>(sh.fns.size());
    Vec<uint8_t> state;
    state.resize(nf);
    Vec<uint32_t> stack, iter;
    for (uint32_t root = 0; root < nf; ++root) {
        if (state[root]) continue;
        stack.push(root), iter.push(0), state[root] = 1;
        while (!stack.empty()) {
            const uint32_t f = stack.back();
            uint32_t& it = iter.back();
            bool pushed = false;
            while (it < sh.edges.size()) {
                const Edge e = sh.edges[it++];
                if (e.from != f) continue;
                if (state[e.to] == 1) {
                    Str m;
                    m << "recursive call to function '" << sh.names.str(sh.fns[e.to].name) << "'";
                    error_at(0, sh.fns[e.to].line, 1, m.c_str());
                    continue;
                }
                if (!state[e.to]) {
                    state[e.to] = 1;
                    stack.push(e.to), iter.push(0);
                    pushed = true;
                    break;
                }
            }
            if (pushed) continue;
            state[f] = 2;
            stack.pop(), iter.pop();
        }
    }
    for (bool changed = true; changed;) {
        changed = false;
        for (const Edge& e : sh.edges)
            if ((sh.fns[e.to].flags & kFnWritesGlobals) && !(sh.fns[e.from].flags & kFnWritesGlobals))
                sh.fns[e.from].flags |= kFnWritesGlobals, changed = true;
    }
}

} // namespace

bool image_format(uint32_t gl_enum) {
    for (const ImageFormat& f : kImageFormats)
        if (f.gl == gl_enum) return true;
    return false;
}

static bool compile_all(Stage stage, const char* const* src, const size_t* len, uint32_t n, const Options& opt, Shader& out) {
    out.stage = stage, out.opt = opt, out.es = opt.es;
    // Each unit is preprocessed on its own; the token streams follow each other, every one ending in EOF
    Vec<Token> toks;
    Vec<size_t> starts;
    Vec<uint32_t> ext, uext;
    uint16_t version = 0;
    bool ok = true;
    bool compat = false;
    uint32_t es = 0; // version of GLSL ES, 0 for desktop GLSL
    for (uint32_t u = 0; u < n && ok; ++u) {
        out.version = opt.es ? 100 : 110, out.es = opt.es, out.es3 = 0;
        out.opt.compat = opt.compat;
        Vec<Token> ut;
        ok = preprocess(out, src[u], len[u], ut, uext) && starts.push(toks.size()) && toks.append(ut.data(), ut.size());
        if (!ok) break;
        const uint32_t lang = out.es ? 100 : out.es3;
        if (u && lang != es) {
            log_str(out.log, "error: shaders of GLSL ES are only linked with shaders of the same version\n");
            return false;
        }
        es = lang;
        if (ext.empty()) ext.copy_from(uext);
        for (size_t i = 0; i < ext.size() && i < uext.size(); ++i) ext[i] = uext[i] > ext[i] ? uext[i] : ext[i];
        version = out.version > version ? out.version : version;
        compat |= out.opt.compat;
    }
    out.opt.compat = compat;
    if (!ok || !n) {
        log_str(out.log, "");
        return false;
    }
    out.version = version;
    // GL_ARB_tessellation_shader enables the stages in any version (its GLSL 1.50 requirement is on implementations)
    if ((stage == Stage::kTessCtrl || stage == Stage::kTessEval) && !ext[kExtTess]) {
        log_str(out.log, "error: tessellation shaders require GLSL 4.00 or '#extension GL_ARB_tessellation_shader'\n");
        return false;
    }
    Str pre;
    prelude_text(out, ext.size() > kExtGpuShader4 && ext[kExtGpuShader4], pre);
    Vec<Token> ptoks;
    if (!tokenize_plain(out, pre.v.data(), pre.v.size(), ptoks)) {
        log_str(out.log, "internal error: built-in declarations failed to tokenize\n");
        return false;
    }
    Parser bp(out, ptoks, ext);
    bp.push_scope();
    bp.precf.back() = 1;
    bp.run(true);
    if (bp.failed) {
        log_str(out.log, "internal error: built-in declarations failed to parse\n");
        return false;
    }
    out.prelude_syms = static_cast<uint32_t>(out.syms.size());
    for (uint32_t i = 0; i < out.prelude_syms; ++i) {
        Symbol& s = out.syms[i];
        bool ro = false;
        uint32_t loc = kNone;
        s.bi = builtin_var(out, out.names.str(s.name), loc, ro);
        s.loc = loc;
        s.flags |= kSymBuiltin;
        if (ro && s.qual != Qual::kVertOut && s.qual != Qual::kPatchOut) s.flags |= kSymReadOnly;
    }
    bool failed = false, coord_use = false, coord_decl = false, coord_ok = true, depth_ok = true;
    uint8_t coord = 0, depth = 0;
    bool depth_use = false;
    for (uint32_t u = 0; u < n; ++u) {
        for (Function& f : out.fns) f.flags &= static_cast<uint8_t>(~kFnVisible);
        Parser up(out, toks, ext);
        up.start = starts[u];
        up.unit_syms = static_cast<uint32_t>(out.syms.size()), up.unit_structs = static_cast<uint32_t>(out.structs.size());
        up.unit_blocks = static_cast<uint32_t>(out.blocks.size()), up.unit_io = static_cast<uint32_t>(out.io_blocks.size());
        up.ents.copy_from(bp.ents);
        up.marks.copy_from(bp.marks);
        up.precf.push(0);
        up.push_scope();
        up.precf.back() = !(out.es && stage == Stage::kFragment);
        if (out.es3) up.default_precisions();
        up.run(false);
        if (u + 1 == n) up.finish();
        failed |= up.failed;
        if (up.coord_decl) {
            coord_ok &= !coord_decl || coord == up.coord;
            coord_decl = true, coord = up.coord;
        } else {
            coord_use |= up.coord_used;
        }
        depth_ok &= !up.depth_decl || !depth || depth == up.depth_decl;
        if (up.depth_decl) depth = up.depth_decl;
        else depth_use |= up.depth_used;
    }
    if (!depth_ok || (depth && depth_use)) {
        log_str(out.log, "error: gl_FragDepth must be redeclared alike in all fragment shaders using it\n");
        failed = true;
    }
    if (!coord_ok || (coord_decl && coord_use)) {
        log_str(out.log, "error: gl_FragCoord must be redeclared alike in all fragment shaders using it\n");
        failed = true;
    }
    // Implicitly sized varyings and arrays in interface blocks get their size from the highest index before the
    // stages are matched
    for (Symbol& s : out.syms) {
        const uint32_t sd = sized_dim(out, s);
        if (s.bi != Bi::kNone || !(s.flags & kSymGlobal) || s.type.dims() <= sd || s.type.dim(sd) >= 0) continue;
        if (s.io_block == kNone && s.qual != Qual::kVarying && !patch_qual(s.qual)) continue;
        s.type = s.type.with_dim(sd, s.max_index >= 0 ? s.max_index + 1 : 1);
    }
    // The same holds for arrays of storage blocks other than the last member
    for (const Block& b : out.blocks) {
        const Struct& st = out.structs[b.strct];
        for (uint32_t i = 0; i + 1 < st.count && b.storage; ++i) {
            Member& m = out.members[st.first + i];
            if (!m.type.unsized()) continue;
            if (m.max_index < 0 || m.dyn_index) out.flags |= kShNoSize;
            else m.type = m.type.with_length(m.max_index + 1);
            if (!b.instance) out.syms[b.sym + i].type = m.type;
        }
    }
    for (int k = 0; k < 2; ++k)
        if (out.per_vertex[k] && out.per_vertex_bare[k]) {
            log_str(out.log, "error: gl_PerVertex redeclared by only some shaders of the stage using it\n");
            failed = true;
        }
    // GLSL ES 3.00 section 4.3.8.2: a single output may leave its location out
    uint32_t outs = 0, bare = 0;
    for (uint32_t i = out.prelude_syms; i < out.syms.size() && out.es3; ++i)
        if (out.syms[i].qual == Qual::kFragOut) ++outs, bare += out.syms[i].loc == kNone;
    if (outs > 1 && bare) {
        log_str(out.log, "error: several fragment shader outputs need a layout(location) each\n");
        failed = true;
    }
    out.flags |= (coord & 1 ? kShUpperLeft : 0u) | (coord & 2 ? kShPixelInteger : 0u);
    ok = !failed && !out.nodes.failed() && !out.syms.failed() && !out.consts.failed() && !out.lists.failed() &&
         !out.fns.failed() && !out.names.pool.failed();
    if (!ok && !failed) log_str(out.log, "error: out of memory\n");
    for (uint32_t g : out.globals) {
        const Symbol& s = out.syms[g];
        if (s.bi == Bi::kFragColor && (s.flags & kSymWritten)) out.flags |= kShFragColor;
        if (s.bi == Bi::kFragData && (s.flags & kSymWritten)) out.flags |= kShFragData;
        if (s.bi == Bi::kFragDepth && (s.flags & kSymWritten)) out.flags |= kShFragDepth;
        if (s.qual == Qual::kFragOut && (s.flags & kSymWritten)) out.flags |= kShFragOut;
    }
    for (uint32_t i = 0; i < out.prelude_syms; ++i) {
        const Symbol& s = out.syms[i];
        if (s.bi == Bi::kFragColor && (s.flags & kSymWritten)) out.flags |= kShFragColor;
        if (s.bi == Bi::kFragData && (s.flags & kSymWritten)) out.flags |= kShFragData;
        if (s.bi == Bi::kFragDepth && (s.flags & kSymWritten)) out.flags |= kShFragDepth;
    }
    if (ok && (out.flags & kShFragColor) && (out.flags & kShFragData)) {
        log_str(out.log, "error: gl_FragColor and gl_FragData cannot both be written\n");
        ok = false;
    }
    if (ok && (out.flags & kShFragOut) && (out.flags & (kShFragColor | kShFragData))) {
        log_str(out.log, "error: gl_FragColor and gl_FragData cannot be written next to user-defined outputs\n");
        ok = false;
    }
    log_str(out.log, "");
    return ok;
}

bool compile(Stage stage, const char* src, size_t len, const Options& opt, Shader& out) {
    return compile_units(stage, &src, &len, 1, opt, out);
}

bool compile_units(Stage stage, const char* const* src, const size_t* len, uint32_t n, const Options& opt, Shader& out) {
    return fill(out, [&](Shader& made) { return compile_all(stage, src, len, n, opt, made); });
}

} // namespace gpu::shader::glsl
