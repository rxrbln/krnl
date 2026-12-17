// GLSL parser and semantic analysis: declarations, statements, expression typing, overload resolution
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/glsl/internal.h"

namespace gpu::shader::glsl {
namespace {

enum EntKind : uint8_t { kEntVar, kEntStruct, kEntFn, kEntBlock, kEntIoBlock };

constexpr uint32_t kIoName = 0x80000000u; // Ent::id of a kEntBlock naming an input or output block

struct Ent {
    uint32_t name;
    EntKind kind;
    uint32_t id;
};

struct Quals {
    Qual q = Qual::kNone;
    bool invariant = false, centroid = false, prec = false, konst = false;
    bool io = false;                     // declared with in / out instead of attribute / varying
    uint16_t interp = 0;                 // kSymFlat, kSymNoPersp or kSymSmooth
    uint32_t loc = kNone, index = kNone; // layout(location = N, index = M)
    Packing packing = Packing::kNone;    // layout(std140 / shared / packed)
    uint8_t major = 0;                   // layout(column_major: 1, row_major: 2)
    uint8_t coord = 0;                   // layout(origin_upper_left: 1, pixel_center_integer: 2)
    uint8_t prims = 0;                   // geometry shader primitive: bit in kGsLayouts
    uint32_t max_vertices = kNone;       // layout(max_vertices = N)
    uint8_t depth = 0;                   // layout(depth_any: 1, depth_greater: 2, depth_less: 3, depth_unchanged: 4)
    uint32_t binding = kNone, component = kNone, offset = kNone, align = kNone;
    uint32_t xfb_buffer = kNone, xfb_offset = kNone, xfb_stride = kNone;
    bool layout = false;                 // has a layout qualifier, the first at token at
    Token at{};
};

struct Parser {
    Parser(Shader& s, const Vec<Token>& t, const Vec<uint32_t>& e) : sh(s), tk(t), ext(e) {}
    Shader& sh;
    const Vec<Token>& tk;
    const Vec<uint32_t>& ext;
    size_t p = 0, start = 0; // start: first token of the compilation unit
    uint32_t unit_syms = 0, unit_structs = 0, unit_blocks = 0, unit_io = 0; // those of earlier compilation units lie below
    Packing def_packing = Packing::kShared; // layout(...) uniform;
    uint8_t def_major = 1, def_xfb = 0; // layout(xfb_buffer = N) out;
    bool coord_used = false, coord_decl = false; // gl_FragCoord used, and redeclared with the layout qualifiers
    uint8_t coord = 0;
    bool depth_used = false; // gl_FragDepth used, and redeclared with a depth layout
    uint8_t depth_decl = 0;
    bool pv_decl[2] = {false, false}, pv_alone = false; // gl_PerVertex redeclared, a member of it redeclared alone
    bool builtin = false, dead = false, failed = false;
    uint32_t cur_fn = kNone;
    bool saw_return = false; // the function body being parsed has a return statement
    int loops = 0, switches = 0;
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
    }
    void pop_scope() {
        ents.resize(marks.back());
        marks.pop();
        precf.pop();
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
    bool allow_conv() const { return !sh.es && sh.version >= 120; }
    bool can_conv(const Type& from, const Type& to) const {
        return allow_conv() && from.integer() && to.base == Base::kFloat && !from.arr() && !to.arr() &&
               from.cols == 1 && to.cols == 1 && from.rows == to.rows;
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
    uint32_t unary(Uop op, uint32_t a, const Token& at);
    uint32_t binary(Bop op, uint32_t l, uint32_t r, const Token& at);
    Type arith(Bop op, uint32_t& l, uint32_t& r, const Token& at);
    Type int_arith(Bop op, uint32_t l, uint32_t r, const Token& at);
    uint32_t logical(T op, uint32_t l, uint32_t r, const Token& at);
    uint32_t assign(Bop op, uint32_t l, uint32_t r, const Token& at);
    uint32_t ternary(uint32_t c, uint32_t a, uint32_t b, const Token& at);
    uint32_t index(uint32_t base, uint32_t idx, const Token& at);
    uint32_t field(uint32_t base, const Token& name);
    uint32_t block_member(uint32_t block, uint32_t sym, const Token& at);
    uint32_t ctor(const Type& t, Vec<uint32_t>& args, const Token& at);
    uint32_t call(uint32_t name, Vec<uint32_t>& args, const Token& at);
    uint32_t user_call(uint32_t name, Vec<uint32_t>& args, const Token& at);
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
    void uniform_block(const Quals& q);
    void stage_layout(const Quals& q);
    void gs_sizes(const Token& at);
    int32_t gs_len = 0; // explicit size of an earlier input array
    int32_t gs_size(int32_t n, const Token& at);
    void io_block(const Quals& q);
    const char* view_ext(const Symbol& s) const;
    void need_ext(const Token& at, const Symbol& s, const char* ext_name);
    void per_vertex(const Quals& q, const Vec<Symbol>& mem, const Token& nm);
    bool io_base_ok(const Type& t) const;
    bool block_members(const Quals& q, Vec<Member>& mem);
    Type parse_type(bool& prec, bool allow_array = true);
    Type struct_spec();
    Type array_suffix(Type t);
    bool check_prec(const Type& t, bool explicit_prec, const Token& at);

    void external();
    uint32_t declaration(const Quals& q, const Type& t, bool prec, const Token& at);
    uint32_t declarator(const Quals& q, Type t, const Token& name, bool local);
    uint32_t max_elems(Bi b) const;
    void sum_distances(const Token& name);
    void redeclare_builtin(const Quals& q, const Type& t, const Token& name, uint32_t init);
    void check_io_type(const Quals& q, const Type& t, const Token& name);
    uint32_t switch_stmt();
    void function(const Type& ret, const Token& name);
    uint32_t statement(bool new_scope = true);
    uint32_t compound(bool new_scope);
    uint32_t simple_or_decl();
    uint32_t condition();
    bool stmt_is_decl() const;
    void precision_stmt();
    void invariant_stmt();

    void run(bool prelude);
    void resolve_prototypes();
    void finish();
};

// ---- Expression typing ----

uint32_t Parser::sym_ref(uint32_t sid, const Token& at) {
    Symbol& s = sh.syms[sid];
    s.flags |= kSymUsed;
    if (s.hidden) error(at, "not a member of the redeclared gl_PerVertex");
    if (const char* x = s.qual == Qual::kGeomIn ? view_ext(s) : nullptr) need_ext(at, s, x);
    coord_used |= s.bi == Bi::kFragCoord;
    depth_used |= s.bi == Bi::kFragDepth;
    if (const bool in = s.qual == Qual::kGeomIn; sh.stage != Stage::kFragment && per_vertex_member(s.bi) && !pv_decl[in]) sh.per_vertex_bare[in] = true;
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

// Validates an l-value and marks written symbols
bool Parser::lvalue(uint32_t n, bool mark, const char* what) {
    const Node nd = sh.nodes[n];
    switch (nd.kind) {
    case NK::kVar: {
        Symbol& s = sh.syms[nd.a];
        const char* why = nullptr;
        if (s.qual == Qual::kConst) why = "constant";
        else if (s.qual == Qual::kUniform) why = "uniform";
        else if (s.qual == Qual::kAttribute) why = "attribute";
        else if (s.qual == Qual::kGeomIn) why = "geometry shader input";
        else if (s.qual == Qual::kVarying && sh.stage == Stage::kFragment) why = "fragment shader varying";
        else if (s.flags & kSymReadOnly) why = (s.flags & kSymParam) ? "read-only parameter" : (s.flags & kSymBuiltin) ? "read-only built-in variable" : "constant";
        else if (s.type.base == Base::kSampler || has_sampler(sh, s.type)) why = "sampler";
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
        if (!v130()) {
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

// Result type of + - * / after implicit conversion; converts l/r in place
Type Parser::arith(Bop op, uint32_t& l, uint32_t& r, const Token& at) {
    if (op >= kMod) return int_arith(op, l, r, at);
    Type a = ty(l), b = ty(r);
    if (!a.numeric() || !b.numeric() || a.arr() || b.arr()) {
        type_error(l, "invalid operands to arithmetic operator:", a, " and ", &b);
        return err_type();
    }
    if (a.base != b.base) {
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

// Result type of % << >> & | ^ (GLSL 1.30 section 5.9): no implicit conversions
Type Parser::int_arith(Bop op, uint32_t l, uint32_t r, const Token& at) {
    const Type a = ty(l), b = ty(r);
    if (!v130()) {
        error(at, "integer operators '%', '<<', '>>', '&', '|' and '^' require GLSL 1.30");
        return err_type();
    }
    if (!a.integer() || !b.integer() || a.arr() || b.arr()) {
        type_error(l, "integer operator requires integer operands, found", a, " and ", &b);
        return err_type();
    }
    const bool shift = op == kShl || op == kShr;
    if (!shift && a.base != b.base) {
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
        if (a.base == Base::kSampler || has_sampler(sh, a) || a.base == Base::kVoid) {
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
    if (ty(a).base == Base::kSampler || (ty(a).arr() && (sh.es || sh.version < 120))) {
        type_error(a, "invalid '?:' operand type", ty(a));
        return err_node(at);
    }
    if (is_const(c)) return cval(c) ? a : b;
    return node(NK::kCond, ty(a), at, c, a, b);
}

// Tracks constant / dynamic indexing of a variable for array sizing and link-time I/O allocation
void Parser::note_index(uint32_t base, uint32_t idx) {
    uint32_t n = base;
    while (sh.nodes[n].kind == NK::kIndex || sh.nodes[n].kind == NK::kField || sh.nodes[n].kind == NK::kSwizzle)
        n = sh.nodes[n].a;
    if (sh.nodes[n].kind != NK::kVar) return;
    Symbol& s = sh.syms[sh.nodes[n].a];
    // Vertices are selected by the operand itself
    if (n == base && s.qual == Qual::kGeomIn) {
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
        if (!size && b.kind == NK::kVar && sh.syms[b.a].qual == Qual::kGeomIn && &b == &bn) size = 6; // until the layout is known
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
        if (bt.length() < 0) {
            error_n(idx, "implicitly sized array indexed with a non-constant expression");
            return err_node(at);
        }
        // Desktop GLSL before 1.30 allows non-constant indices into plain sampler arrays (as Mesa)
        const bool samp_dyn = !sh.es && sh.version < 130 && bt.arr() && rt.base == Base::kSampler;
        if (const Node& b = sh.nodes[base]; b.kind == NK::kVar && sh.syms[b.a].block != kNone && sh.syms[b.a].memb == kNone) {
            error_n(idx, "uniform block arrays must be indexed with constant expressions");
            return err_node(at);
        }
        if (has_sampler(sh, rt) && !samp_dyn) {
            error_n(idx, "sampler arrays must be indexed with constant expressions");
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
    if (t.base == Base::kSampler || t.base == Base::kVoid) {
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

uint32_t Parser::user_call(uint32_t name, Vec<uint32_t>& args, const Token& at) {
    uint32_t best = kNone;
    int matches = 0;
    for (int pass = 0; pass < 2 && !matches; ++pass) {
        if (pass && !allow_conv()) break;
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
            if (ok) best = f, ++matches;
        }
    }
    if (!matches) {
        Str m;
        m << "no matching overload for call to '" << sh.names.str(name) << "'";
        error(at, m.c_str());
        return err_node(at);
    }
    if (matches > 1) {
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
        } else {
            args[i] = conv(args[i], ps.type);
        }
    }
    if (cur_fn != kNone) sh.edges.push({cur_fn, best});
    return node(NK::kCall, fn.ret, at, best, list(args), static_cast<uint32_t>(args.size()));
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
                                   : (is_builtin_fn(nm) ? -1 : 0);
    if (r == 1) {
        for (uint32_t i = 0; i < bm.n; ++i)
            if (bm.conv_mask & (1u << i)) args[i] = conv(args[i], bm.params[i]);
        if (bm.in == In::kModf && !lvalue(args[1], true, "out parameter")) return err_node(at);
        if (const uint32_t o = tex_offset_arg(bm.in); o && !is_const(args[o])) {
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
        else if (!sh.es && is_const(l) && is_const(r)) l = r, ++seq_folds;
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
        bool prec = false;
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
            bool prec = false;
            const Type ct = parse_type(prec);
            if (!expect(T::kLParen, "expected '(' after structure name in constructor")) return err_node(t);
            Vec<uint32_t> args;
            call_args(args);
            return ctor(ct, args, t);
        }
        advance();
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
            m << (e ? "function '" : "undeclared identifier '") << sh.names.str(t.val) << (e ? "' used as a variable" : "'");
            error(t, m.c_str());
            return err_node(t);
        }
        if (sh.syms[e->id].bi == Bi::kInstanceId && !ext[kExtInstanced]) {
            error(t, "gl_InstanceID requires '#extension GL_ARB_draw_instanced'");
            return err_node(t);
        }
        if (sh.syms[e->id].bi == Bi::kDrawParam && !ext[kExtDrawParams]) {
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

bool Parser::qual_start() const {
    switch (cur().kind) {
    case T::kConst: case T::kAttribute: case T::kUniform: case T::kVarying: case T::kCentroid: case T::kInvariant:
    case T::kFlat: case T::kSmooth: case T::kNoPerspective: case T::kIn: case T::kOut: case T::kInout: case T::kLayout:
        return true;
    default: return false;
    }
}

// Layout qualifier names are not case sensitive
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

enum : uint8_t { kInUniform = 1, kInIo = 2 }; // layout qualifiers of a uniform or interface block member

// Layout qualifiers with a value, and the extensions that bring them
struct LayoutValue {
    const char* name;
    uint32_t Quals::*at;
    uint32_t ext[3];
    uint8_t member; // also for members of a block: kInUniform, kInIo
};
static constexpr LayoutValue kLayoutValues[] = {
    {"location", &Quals::loc, {kExtExplicitAttribLoc, kExtUniformLoc, kExtSeparate}, kInIo},
    {"index", &Quals::index, {kExtExplicitAttribLoc, kExtExplicitAttribLoc, kExtExplicitAttribLoc}, 0},
    {"binding", &Quals::binding, {kExt420Pack, kExt420Pack, kExt420Pack}, 0},
    {"component", &Quals::component, {kExtEnhanced, kExtEnhanced, kExtEnhanced}, kInIo},
    {"offset", &Quals::offset, {kExtEnhanced, kExtEnhanced, kExtEnhanced}, kInUniform},
    {"align", &Quals::align, {kExtEnhanced, kExtEnhanced, kExtEnhanced}, kInUniform},
    {"xfb_buffer", &Quals::xfb_buffer, {kExtEnhanced, kExtEnhanced, kExtEnhanced}, kInIo},
    {"xfb_offset", &Quals::xfb_offset, {kExtEnhanced, kExtEnhanced, kExtEnhanced}, kInIo},
    {"xfb_stride", &Quals::xfb_stride, {kExtEnhanced, kExtEnhanced, kExtEnhanced}, kInIo},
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
        if (!is(T::kReserved) && !is(T::kIdent)) return expect(T::kIdent, "expected layout qualifier name");
        advance();
        const char* nm = sh.names.str(id.val);
        if (ext[kExtUbo] && member != kInIo) {
            constexpr const char* kPack[] = {"shared", "packed", "std140"};
            constexpr const char* kMajor[] = {"column_major", "row_major"};
            bool known = false;
            for (uint8_t k = 0; k < 3; ++k)
                if (layout_name(nm, kPack[k])) {
                    q.packing = static_cast<Packing>(k + 1), known = true;
                    if (member) error(id, "block packing qualifiers are not allowed on block members");
                }
            for (uint8_t k = 0; k < 2; ++k)
                if (layout_name(nm, kMajor[k])) q.major = static_cast<uint8_t>(k + 1), known = true;
            if (known) continue;
        }
        if (ext[kExtFragCoord] && !member) {
            const uint8_t c = layout_name(nm, "origin_upper_left") ? 1 : layout_name(nm, "pixel_center_integer") ? 2 : 0;
            q.coord |= c;
            if (c) continue;
        }
        if ((ext[kExtConsDepth] || ext[kExtAmdConsDepth]) && sh.stage == Stage::kFragment && !member) {
            constexpr const char* kDepth[] = {"depth_any", "depth_greater", "depth_less", "depth_unchanged"};
            bool known = false;
            for (uint8_t k = 0; k < 4; ++k)
                if (layout_name(nm, kDepth[k])) q.depth = static_cast<uint8_t>(k + 1), known = true;
            if (known) continue;
        }
        const bool gs = sh.stage == Stage::kGeometry && sh.v150() && !member;
        if (gs) {
            uint8_t bit = 0;
            for (uint32_t k = 0; k < sizeof(kGsLayouts) / sizeof(kGsLayouts[0]); ++k)
                if (layout_name(nm, kGsLayouts[k].name)) bit = static_cast<uint8_t>(1u << k);
            if (bit && q.prims) {
                error(id, "more than one primitive type in a layout qualifier");
                return false;
            }
            q.prims |= bit;
            if (bit) continue;
        }
        uint32_t Quals::*at = gs && layout_name(nm, "max_vertices") ? &Quals::max_vertices : nullptr;
        uint32_t bit = at ? 1u << 31 : 0;
        for (uint32_t k = 0; k < sizeof(kLayoutValues) / sizeof(kLayoutValues[0]); ++k) {
            const LayoutValue& v = kLayoutValues[k];
            if (str_eq(nm, v.name) && (!member || (v.member & member)) && (ext[v.ext[0]] || ext[v.ext[1]] || ext[v.ext[2]])) at = v.at, bit = 1u << k;
        }
        if (!at) {
            Str m;
            m << "unknown layout qualifier '" << nm << "'";
            error(id, m.c_str());
            return false;
        }
        if ((seen & bit) && !ext[kExtEnhanced]) {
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
    if (v.kind != T::kIntLit || v.val > 0x7fffffffu || (la(1).kind != T::kComma && la(1).kind != T::kRParen)) {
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
    const bool blk = q.packing != Packing::kNone || q.major, uni = q.q == Qual::kUniform, fs = sh.stage == Stage::kFragment;
    const bool xfb = q.xfb_buffer != kNone || q.xfb_offset != kNone || q.xfb_stride != kNone;
    const bool out = q.io && (q.q == Qual::kFragOut || (q.q == Qual::kVarying && !fs));
    if ((q.prims || q.max_vertices != kNone) && (blk || q.loc != kNone || q.index != kNone || !q.io || !is(T::kSemi)))
        return bad("geometry shader layout qualifiers only apply to 'in' or 'out' alone");
    if (q.coord && (!(q.q == Qual::kVarying && fs) || blk || q.loc != kNone || q.index != kNone))
        return bad("fragment coordinate layout qualifiers only apply to 'in vec4 gl_FragCoord'");
    if (q.depth && !(q.io && q.q == Qual::kFragOut)) return bad("depth layout qualifiers only apply to 'out float gl_FragDepth'");
    if (blk && (!uni || q.loc != kNone || q.index != kNone)) return bad("uniform block layout qualifiers must be followed by 'uniform'");
    if (q.binding != kNone && !uni) return bad("layout(binding) only applies to samplers and uniform blocks");
    if ((q.offset != kNone || q.align != kNone) && !uni) return bad("layout(offset) and layout(align) only apply to uniform blocks and their members");
    if (q.align != kNone && (!q.align || q.align & (q.align - 1))) return bad("layout(align) must be a power of two");
    if (q.xfb_offset != kNone && q.xfb_offset % 4) return bad("layout(xfb_offset) must be a multiple of 4");
    if (xfb && (!out || fs)) return bad("transform feedback layout qualifiers only apply to outputs of vertex processing stages");
    if (q.component != kNone && q.loc == kNone) return bad("layout(component) requires a location");
    if (q.component != kNone && q.component > 3) return bad("layout(component) must be 0 to 3");
    if (q.index != kNone && q.loc == kNone) return bad("layout(index) requires a location");
    if (q.index != kNone && q.index > 1) return bad("layout(index) must be 0 or 1");
    if (q.loc == kNone) return true;
    if (uni) {
        if (!ext[kExtUniformLoc]) return bad("layout qualifiers must be followed by 'in' or 'out'");
        if (q.index != kNone) return bad("layout(index) only applies to fragment shader outputs");
        return q.loc < sh.opt.max_uniform_locations || bad("uniform location exceeds GL_MAX_UNIFORM_LOCATIONS");
    }
    if (!q.io) return bad("layout qualifiers must be followed by 'in' or 'out'");
    if (q.q != Qual::kAttribute && q.q != Qual::kFragOut && !ext[kExtSeparate])
        return bad("layout(location) only applies to vertex shader inputs and fragment shader outputs");
    if (q.q != Qual::kFragOut && q.index != kNone) return bad("layout(index) only applies to fragment shader outputs");
    return true;
}

// Qualifiers of a declaration; before GLSL 4.20 they come as layout, invariant, interpolation and centroid, storage
bool Parser::parse_quals(Quals& q) {
    const bool vs = sh.stage == Stage::kVertex, fs = sh.stage == Stage::kFragment;
    Token st = cur(); // the storage qualifier
    for (uint32_t last = 0;; advance()) {
        const Token t = cur();
        const uint16_t interp = is(T::kFlat) ? kSymFlat : is(T::kSmooth) ? kSymSmooth : is(T::kNoPerspective) ? kSymNoPersp : 0;
        const bool io = (v130() && (is(T::kIn) || is(T::kOut) || is(T::kInout))) || ((is(T::kIn) || is(T::kOut)) && (t.flags & kTokIo) && global());
        const bool storage = io || is(T::kConst) || is(T::kAttribute) || is(T::kUniform) || is(T::kVarying);
        const bool prec = relaxed() && (is(T::kLowp) || is(T::kMediump) || is(T::kHighp));
        const uint32_t rank = is(T::kLayout) ? 0 : is(T::kInvariant) ? 1 : interp || is(T::kCentroid) ? 2 : 3;
        if ((rank == 3 && !storage && !prec) || (!rank && !global())) break;
        if (!relaxed() && (rank < last || (rank == last && (rank == 3 || rank == 1)) || (!rank && q.layout))) break;
        last = rank;
        if (!rank) {
            if (!parse_layout(q)) return false;
            --p; // the loop advances
            continue;
        }
        const bool twice = interp ? q.interp != 0 : is(T::kCentroid) ? q.centroid : is(T::kInvariant) ? q.invariant : prec ? q.prec : q.q != Qual::kNone;
        if (twice) {
            error(t, interp ? "more than one interpolation qualifier" : is(T::kCentroid) ? "duplicate 'centroid' qualifier"
                     : is(T::kInvariant) ? "duplicate 'invariant' qualifier" : prec ? "more than one precision qualifier"
                                         : "more than one storage qualifier");
            return false;
        }
        if (interp) q.interp = interp;
        else if (is(T::kCentroid)) q.centroid = true;
        else if (is(T::kInvariant)) q.invariant = true;
        else if (prec) q.prec = true;
        else if (is(T::kInout)) {
            error(t, "'inout' is only allowed for function parameters");
            return false;
        } else {
            st = t;
            q.q = is(T::kConst) ? Qual::kConst : is(T::kAttribute) ? Qual::kAttribute : is(T::kUniform) ? Qual::kUniform : is(T::kVarying) ? Qual::kVarying
                  : is(T::kIn) ? (vs ? Qual::kAttribute : fs ? Qual::kVarying : Qual::kGeomIn) : fs ? Qual::kFragOut : Qual::kVarying;
            q.io = io;
        }
    }
    const bool between = q.q == Qual::kVarying || q.q == Qual::kGeomIn; // two shader stages
    if (q.interp && !(q.io && between)) {
        error(st, "interpolation qualifiers require a vertex shader output or fragment shader input");
        return false;
    }
    if (q.invariant && !q.centroid && q.q == Qual::kFragOut) return check_layout(q);
    if ((q.invariant || q.centroid) && !between) {
        error(st, q.centroid ? "'centroid' requires a varying" : "'invariant' requires a varying or an output");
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

// Members between the braces of a uniform block
bool Parser::block_members(const Quals& q, Vec<Member>& mem) {
    const uint8_t major = q.major ? q.major : def_major;
    const bool fixed = (q.packing != Packing::kNone ? q.packing : def_packing) == Packing::kStd140;
    bool placed = q.align != kNone; // with layout(offset) or layout(align)
    uint32_t end = 0;
    if (q.offset != kNone) error(q.at, "layout(offset) only applies to members of uniform blocks");
    if (q.align != kNone && !fixed) error(q.at, "layout(align) requires a std140 block");
    while (!is(T::kRBrace) && !dead && !is(T::kEof)) {
        Quals mq;
        mq.q = Qual::kUniform;
        for (bool uni = false;;) { // the only storage qualifier members may repeat
            if (is(T::kLayout) && (relaxed() || (!uni && !mq.layout))) {
                if (!parse_layout(mq, kInUniform)) return false;
            } else if (uni || !(uni = accept(T::kUniform))) {
                break;
            }
        }
        if (qual_start()) {
            error(cur(), "qualifiers are not allowed on uniform block members");
            return false;
        }
        if (mq.align != kNone && !check_layout(mq)) return false;
        if ((mq.offset != kNone || mq.align != kNone) && !fixed) error(mq.at, "layout(offset) and layout(align) require a std140 block");
        placed |= mq.offset != kNone || mq.align != kNone;
        size_t k = 0;
        while (la(k).kind == T::kLowp || la(k).kind == T::kMediump || la(k).kind == T::kHighp) ++k;
        if (la(k).kind == T::kStruct) warn(la(k), "GLSL does not allow structure definitions in a uniform block");
        const Token mt = cur();
        bool prec = false;
        const Type base = parse_type(prec, true);
        if (dead || base.err()) return false;
        if (base.base == Base::kVoid) error(mt, "uniform block member cannot be void");
        if (has_sampler(sh, base) || base.base == Base::kSampler) error(mt, "samplers cannot be members of a uniform block");
        do {
            const Token nm = cur();
            if (!expect(T::kIdent, "expected member name")) return false;
            const Type t = array_suffix(base);
            if (t.err()) return false;
            if (t.unsized()) error(nm, "uniform block member arrays must be sized");
            if (is(T::kAssign)) {
                error(cur(), "uniform block members cannot be initialized");
                return false;
            }
            for (const Member& m : mem)
                if (m.name == nm.val) error(nm, "duplicate uniform block member name");
            Member m{nm.val, t, (mq.major ? mq.major : major) == 2};
            const Std140 l = std140(sh, t, m.row_major);
            m.align = mq.align != kNone ? mq.align : q.align != kNone ? q.align : 0;
            if (mq.offset != kNone && mq.offset % l.align) error(nm, "layout(offset) is not a multiple of the base alignment of the member");
            if (mq.offset != kNone && mq.offset < end) error(nm, "layout(offset) lies before the end of the previous member");
            if (mq.offset != kNone) end = mq.offset;
            const uint32_t to = m.align > l.align ? m.align : l.align;
            m.offset = (end + to - 1) & ~(to - 1), end = m.offset + l.size;
            if (end > 0x7fffffffu) return error(nm, "the uniform block is too large"), false;
            mem.push(m);
        } while (accept(T::kComma));
        expect(T::kSemi, "expected ';' after uniform block member");
    }
    for (size_t i = 0; !placed && i < mem.size(); ++i) mem[i].offset = kNone;
    return expect(T::kRBrace, "expected '}'");
}

// uniform Name { members } [instance [ '[' size ']' ]];
void Parser::uniform_block(const Quals& q) {
    const Token nm = cur();
    advance(), advance();
    Vec<Member> mem;
    if (!block_members(q, mem)) {
        while (!is(T::kSemi) && !is(T::kEof)) advance();
        advance();
        return;
    }
    if (mem.empty()) error(nm, "uniform block must have at least one member");
    Block b;
    b.name = nm.val, b.packing = q.packing != Packing::kNone ? q.packing : def_packing, b.binding = q.binding;
    Token inst = nm;
    if (is(T::kIdent)) {
        inst = cur(), b.instance = true;
        advance();
        const Type t = array_suffix(mk(Base::kVoid));
        if (t.err()) return;
        if (t.unsized()) error(inst, "uniform block arrays must be sized");
        b.arr = t;
    }
    expect(T::kSemi, "expected ';' after uniform block");
    if (b.binding != kNone && uint64_t{b.binding} + b.arr.count() > sh.opt.max_uniform_bindings)
        error(nm, "layout(binding) exceeds GL_MAX_UNIFORM_BUFFER_BINDINGS");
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
    if (const Ent* e = lookup_local(b.name); !(e && e->kind == kEntBlock && e->id & kIoName) && taken(b.name)) return;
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
        if (o.name != b.name) continue;
        const Struct& os = sh.structs[o.strct];
        bool same = o.packing == b.packing && o.arr == b.arr && o.instance == b.instance && os.count == mem.size() &&
                    (o.binding == b.binding || o.binding == kNone || b.binding == kNone);
        for (uint32_t k = 0; same && k < os.count; ++k) {
            const Member& m = sh.members[os.first + k];
            same = m.name == mem[k].name && m.type == mem[k].type && m.row_major == mem[k].row_major && m.offset == mem[k].offset && m.align == mem[k].align;
        }
        if (!same) {
            error(nm, "uniform block declared differently in another shader of the stage");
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
        y.qual = Qual::kUniform, y.flags = kSymGlobal, y.block = id, y.line = nm.line;
        for (uint32_t g : sh.globals)
            if (g < unit_syms && sh.syms[g].name == y.name)
                error(nm, "global variable declared with a different type in another shader of the stage");
        sh.syms.push(y);
        const uint32_t sid = static_cast<uint32_t>(sh.syms.size() - 1);
        declare(y.name, kEntVar, sid);
        sh.globals.push(sid);
    }
}

// The vertex count of the input primitive sizes every input array; sizes and indices used before have to fit
void Parser::gs_sizes(const Token& at) {
    const int32_t n = static_cast<int32_t>(gs_prim_vertices(sh.gs_in));
    for (Symbol& s : sh.syms) {
        if (s.qual != Qual::kGeomIn || !s.type.arr()) continue;
        const int32_t len = s.type.length();
        if ((len > 0 && len != n) || s.max_vertex >= n) error(at, "input array size or index does not match the input primitive");
        s.type = s.type.with_length(n);
    }
    for (IoBlock& b : sh.io_blocks)
        if (b.qual == Qual::kGeomIn) b.arr = b.arr.with_length(n);
}

// Size of an input array: that of the layout if known, all explicit ones have to agree
int32_t Parser::gs_size(int32_t n, const Token& at) {
    if (n > 0) {
        const int32_t want = sh.gs_has_in ? static_cast<int32_t>(gs_prim_vertices(sh.gs_in)) : gs_len;
        if (want && n != want) error(at, sh.gs_has_in ? "input array size does not match the input primitive" : "input arrays have different sizes");
        gs_len = n;
    }
    return sh.gs_has_in ? static_cast<int32_t>(gs_prim_vertices(sh.gs_in)) : n;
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

// layout(primitive) in;  layout(primitive, max_vertices = N) out;  layout(xfb_buffer = N, xfb_stride = N) out;
void Parser::stage_layout(const Quals& q) {
    const Token& at = q.at;
    const bool in = q.q == Qual::kGeomIn, xfb = q.xfb_buffer != kNone || q.xfb_stride != kNone;
    if ((!q.prims && q.max_vertices == kNone && !xfb) || q.xfb_offset != kNone) return error(at, "layout qualifier without a declaration");
    if (xfb) def_xfb = xfb_buffer(q, def_xfb);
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
        if (in && first) gs_sizes(at);
    }
    if (q.max_vertices == kNone) return;
    if (q.max_vertices > sh.opt.max_geometry_vertices) error(at, "max_vertices exceeds gl_MaxGeometryOutputVertices");
    else if (sh.gs_max_vertices != kNone && sh.gs_max_vertices != q.max_vertices) error(at, "conflicting max_vertices in layout qualifiers");
    else sh.gs_max_vertices = q.max_vertices;
}

// Shader inputs and outputs are numeric, from GLSL 1.50 on also structures of such members
bool Parser::io_base_ok(const Type& t) const {
    if (t.base == Base::kStruct) return sh.v150() && !has_base(sh, t, Base::kBool) && !has_sampler(sh, t);
    return t.base == Base::kFloat || (t.integer() && v130());
}

// Redeclaration of the built-in block: gives arrays their size and hides the members it leaves out
void Parser::per_vertex(const Quals& q, const Vec<Symbol>& mem, const Token& nm) {
    const bool in = q.q == Qual::kGeomIn;
    Vec<uint32_t> own; // members of the built-in block
    for (uint32_t k = 0; k < sh.prelude_syms; ++k) {
        const Symbol& s = sh.syms[k];
        const Bi b = s.bi;
        if (per_vertex_member(b) && (s.qual == Qual::kGeomIn) == in) own.push(k);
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
            if ((in ? sh.syms[k].io_name : sh.syms[k].name) == m.io_name && !view_ext(sh.syms[k])) o = &sh.syms[k];
        const bool arr = o && o->type.dims() > (in ? 1u : 0u);
        // The vertex shader extensions put these into the block, too
        for (uint32_t k = 0; !o && sh.stage == Stage::kVertex && k < sh.prelude_syms; ++k)
            if (Symbol& s = sh.syms[k]; (s.bi == Bi::kLayer || s.bi == Bi::kViewport) && s.name == m.io_name && !view_ext(s)) o = &s;
        if (!o || o->type.base_elem() != m.type.base_elem() || arr != (m.type.array != 0) || m.type.dims() > 1) {
            error(nm, "gl_PerVertex redeclared with a member the built-in block does not have");
            continue;
        }
        const uint32_t max = max_elems(o->bi);
        if (m.type.array > 0 && static_cast<uint32_t>(m.type.array) > max) error(nm, "array in gl_PerVertex exceeds its maximum size");
        else if (m.type.array > 0 && (in ? o->type.dims() > 1 : true)) o->type.array = m.type.array;
        o->hidden = false;
        if (per_vertex_member(o->bi)) mask |= 1u << static_cast<uint32_t>(o->bi); // geometry shaders do not read the others
        if (m.xfb_offset != kNone) o->xfb_offset = m.xfb_offset, o->xfb_buffer = m.xfb_buffer;
    }
    sum_distances(nm);
    pv_decl[in] = true;
    if (sh.per_vertex[in] && sh.per_vertex[in] != mask) error(nm, "gl_PerVertex redeclared differently in another shader of the stage");
    sh.per_vertex[in] = mask;
}

// in / out Name { members } [instance [ '[' size ']' ]];
void Parser::io_block(const Quals& q) {
    const Token nm = cur();
    const bool gin = q.q == Qual::kGeomIn, in = gin || (q.q == Qual::kVarying && sh.stage == Stage::kFragment);
    advance(), advance();
    Vec<Symbol> mem;
    uint32_t next_loc = q.loc; // of a member without a location of its own
    bool with_loc = false, without = false;
    const uint8_t xfb = in ? 0 : xfb_buffer(q, def_xfb);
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
            else if (is(T::kCentroid) && !mq.centroid) mq.centroid = true;
            else if (is(T::kInvariant) && !mq.invariant && !in) mq.invariant = true;
            else if (is(in ? T::kIn : T::kOut) && !io) io = true;
            else if (dead) break;
            else {
                error(cur(), "qualifier not allowed on an interface block member");
                dead = true;
            }
        }
        if (!dead && !check_layout(mq)) dead = true;
        if (!in && mq.layout && xfb_buffer(mq, xfb) != xfb) error(mq.at, "layout(xfb_buffer) differs from that of the block");
        if (is(T::kStruct)) error(cur(), "structures cannot be defined in an interface block");
        const Token mt = cur();
        bool prec = false;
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
            s.flags = static_cast<uint16_t>(kSymGlobal | interp | (mq.centroid || q.centroid ? kSymCentroid : 0) |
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
    if (gin && !b.arr.arr()) return error(nm, "geometry shader input blocks must be arrays");
    if (!gin && b.arr.unsized()) return error(inst, "interface block arrays must be sized");
    if (!gin && b.arr.arr() && with_loc) error(inst, "members of a block array cannot have a location"); // GLSL 4.50 section 4.4.1
    if (gin) b.arr = b.arr.with_length(gs_size(b.arr.length(), inst));
    const char* bs = sh.names.str(b.name);
    if (!builtin && starts_with(bs, "gl_")) {
        const bool known = str_eq(bs, "gl_PerVertex") && (gin ? str_eq(sh.names.str(inst.val), "gl_in") : !b.instance);
        if (!known) return error(nm, "identifiers starting with 'gl_' are reserved");
        if (b.arr.dims() > (gin ? 1u : 0u)) return error(inst, "gl_PerVertex redeclared with other array dimensions");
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
        bool same = o.count == b.count && o.instance == b.instance && (gin ? o.arr.elem() == b.arr.elem() : o.arr == b.arr);
        for (uint32_t k = 0; same && k < o.count; ++k) {
            const Symbol& m = sh.syms[o.first + k];
            same = m.io_name == mem[k].io_name && m.type.base_elem() == mem[k].type.base_elem() && m.loc == mem[k].loc &&
                   m.comp == mem[k].comp && m.xfb_offset == mem[k].xfb_offset && m.xfb_buffer == mem[k].xfb_buffer &&
                   ((m.flags ^ mem[k].flags) & (kSymInterp | kSymCentroid)) == 0;
        }
        if (!same) return error(nm, "interface block declared differently in another shader of the stage");
        id = i;
    }
    if (id == kNone) {
        id = static_cast<uint32_t>(sh.io_blocks.size()), b.first = static_cast<uint32_t>(sh.syms.size());
        sh.io_blocks.push(b);
        for (Symbol& m : mem) {
            Str full;
            full << bs << '.' << sh.names.str(m.io_name);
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
    if (!expect(T::kLBrace, "expected '{' in structure definition")) return err_type();
    if (!global() && !builtin && name != kNone && lookup_local(name)) {
        error(at, "structure name redefined in this scope");
    }
    Vec<Member> mem;
    while (!is(T::kRBrace) && !dead && !is(T::kEof)) {
        bool prec = false;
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
            const Type t = array_suffix(base);
            if (t.unsized()) error(nm, "structure member arrays must be sized");
            for (const Member& m : mem)
                if (m.name == nm.val) error(nm, "duplicate structure member name");
            mem.push({nm.val, t});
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

Type Parser::parse_type(bool& prec, bool allow_array) {
    prec = false;
    while (is(T::kLowp) || is(T::kMediump) || is(T::kHighp)) prec = true, advance();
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
    if (prec && !sh.es && !ty_.numeric() && ty_.base != Base::kSampler && !ty_.err())
        error(t, "precision qualifiers only apply to floating-point, integer and sampler types");
    return ty_;
}

bool Parser::check_prec(const Type& t, bool explicit_prec, const Token& at) {
    if (!sh.es || builtin || explicit_prec || sh.stage != Stage::kFragment) return true;
    if (t.elem().base != Base::kFloat || precf.back()) return true;
    error(at, "no precision specified for float (missing default precision statement)");
    return false;
}

void Parser::precision_stmt() {
    const Token at = cur();
    advance();
    const bool has = is(T::kLowp) || is(T::kMediump) || is(T::kHighp);
    if (!has) {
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
    else if (t != mk(Base::kInt) && t.base != Base::kSampler) error(tt, "precision statement requires float, int or a sampler type");
    (void)at;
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
        const bool out = s.qual == Qual::kVarying || s.qual == Qual::kFragOut;
        if (!out && (s.bi == Bi::kNone || s.bi == Bi::kState || s.bi == Bi::kAttrib))
            error(nm, "only varyings and built-in special variables can be declared invariant");
        else if (s.flags & kSymUsed) error(nm, "invariant declaration after a use of the variable"); // GLSL 1.20 section 4.6.1
        s.flags |= kSymInvariant;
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
        if (const Symbol& s = sh.syms[k]; is_distance(s.bi) && s.qual == Qual::kVarying && s.type.array > 0) n += static_cast<uint32_t>(s.type.array);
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
    if (s && s->bi == Bi::kFragCoord && ext[kExtFragCoord] && t == s->type && !q.interp && !q.centroid && !q.invariant) {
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
        s->flags = static_cast<uint16_t>((s->flags & ~kSymInterp) | q.interp | (q.centroid ? kSymCentroid : 0) |
                                         (q.invariant ? kSymInvariant : 0));
        return;
    }
    error(nm, "identifiers starting with 'gl_' are reserved");
    Symbol n; // declared anyway to avoid follow-on errors
    n.name = nm.val, n.type = t, n.line = nm.line;
    sh.syms.push(n);
    declare(nm.val, kEntVar, static_cast<uint32_t>(sh.syms.size() - 1));
}

// Types of shader inputs and outputs (GLSL 1.30 sections 4.3.4 and 4.3.6; only floating point before)
void Parser::check_io_type(const Quals& q, const Type& t, const Token& nm) {
    const bool ok_base = io_base_ok(t);
    if (sh.stage == Stage::kGeometry && !q.io && !builtin && (q.q == Qual::kAttribute || (q.q == Qual::kVarying && !sh.compat())))
        error(nm, "geometry shaders declare inputs and outputs with 'in' and 'out'");
    if (q.q == Qual::kGeomIn) {
        if (!ok_base) error(nm, "geometry shader inputs must be arrays of numeric types");
        else if (!t.arr()) error(nm, "geometry shader inputs must be arrays");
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

uint32_t Parser::declarator(const Quals& q, Type t, const Token& nm, bool local) {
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
    if (t.unsized() && ((local && sh.es) || q.q == Qual::kConst || init != kNone)) {
        error(nm, "array must be sized");
        t = t.with_length(1); // keep declaring to avoid follow-on errors
    }
    Qual qq = q.q;
    const bool io = qq == Qual::kAttribute || qq == Qual::kVarying || qq == Qual::kFragOut || qq == Qual::kGeomIn;
    const bool st_io = io || qq == Qual::kUniform;
    if (local && st_io) {
        error(nm, "storage qualifier not allowed for local variables");
        return kNone;
    }
    check_io_type(q, t, nm);
    if (qq == Qual::kGeomIn && t.arr()) t = t.with_length(gs_size(t.length(), nm));
    const uint8_t comp = q.component != kNone ? check_component(q, t, nm) : kNoComp;
    const uint8_t xfb = qq == Qual::kVarying && sh.stage != Stage::kFragment ? xfb_buffer(q, def_xfb) : 0;
    if (q.xfb_offset != kNone && t.unsized()) error(nm, "unsized arrays cannot be captured by transform feedback");
    if (q.binding != kNone) {
        if (t.base != Base::kSampler) error(nm, "layout(binding) only applies to samplers and uniform blocks");
        else if (uint64_t{q.binding} + t.count() > sh.opt.max_combined_texture_units) error(nm, "layout(binding) exceeds gl_MaxCombinedTextureImageUnits");
    }
    if ((t.base == Base::kSampler || has_sampler(sh, t)) && qq != Qual::kUniform && !builtin)
        error(nm, "samplers must be uniforms or function parameters");
    if (qq == Qual::kConst && init == kNone) {
        error(nm, "const variable requires an initializer");
        return kNone;
    }
    if (init != kNone && io) {
        error(eq, "shader inputs and outputs cannot be initialized");
        init = kNone;
    }
    if (init != kNone && qq == Qual::kUniform && (sh.es || sh.version < 120)) {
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
            if (sh.es) error(eq, "global initializers must be constant expressions in GLSL ES");
            else warn(eq, "non-constant global initializer evaluated at the start of main()");
        }
    }
    // Globals of the same stage share one definition across compilation units
    if (!local && !builtin)
        for (uint32_t g : sh.globals) {
            if (g >= unit_syms || sh.syms[g].name != nm.val) continue;
            Symbol& ps = sh.syms[g];
            const bool sized = !t.unsized() && !ps.type.unsized();
            if (ps.block != kNone || ps.qual != qq || t.elem() != ps.type.elem() || t.arr() != ps.type.arr() || (sized && t != ps.type) ||
                (t.arr() && t.length() > 0 && ps.max_index >= t.length())) {
                error(nm, "global variable declared with a different type in another shader of the stage");
                return kNone;
            }
            if (qq == Qual::kVarying && (q.centroid != ((ps.flags & kSymCentroid) != 0) ||
                                         q.invariant != ((ps.flags & kSymInvariant) != 0))) {
                error(nm, q.centroid != ((ps.flags & kSymCentroid) != 0)
                              ? "varying declared with mismatched centroid qualifiers in another shader of the stage"
                              : "varying declared with mismatched invariant qualifiers in another shader of the stage");
                return kNone;
            }
            if (qq == Qual::kVarying && q.interp != (ps.flags & kSymInterp)) {
                error(nm, "varying declared with mismatched interpolation qualifiers in another shader of the stage");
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
    s.name = nm.val, s.type = t, s.qual = qq, s.line = nm.line;
    if (init != kNone && !local) s.flags |= kSymInitialized;
    if (q.invariant) s.flags |= kSymInvariant;
    if (q.centroid) s.flags |= kSymCentroid;
    s.flags |= q.interp;
    if (constant) s.flags |= kSymReadOnly;
    s.binding = q.binding;
    s.comp = comp, s.xfb_offset = q.xfb_offset, s.xfb_buffer = xfb;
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

uint32_t Parser::declaration(const Quals& q, const Type& t, bool prec, const Token& at) {
    Vec<uint32_t> stmts;
    if (accept(T::kSemi)) {
        if (t.base != Base::kStruct) warn(at, "empty declaration");
        return kNone;
    }
    check_prec(t, prec || q.prec, at);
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

void Parser::function(const Type& ret, const Token& name) {
    advance(); // '('
    const char* nm = sh.names.str(name.val);
    if (!builtin && starts_with(nm, "gl_")) error(name, "identifiers starting with 'gl_' are reserved");
    if (sh.es && is_builtin_fn(nm)) error(name, "built-in functions cannot be redefined in GLSL ES");
    if (const Ent* e = lookup(name.val); e && e->kind != kEntFn && (e->kind != kEntVar || !fn_namespace())) {
        Str m;
        m << "'" << nm << "' redeclared as a function";
        error(name, m.c_str());
    }
    if (ret.arr() && (sh.es || sh.version < 120)) error(name, "array return types require GLSL 1.20");
    if (ret.unsized()) error(name, "function return arrays must be sized");
    if (ret.base == Base::kSampler || has_sampler(sh, ret)) error(name, "functions cannot return samplers");
    bool declared = false;
    for (uint32_t i = marks.size() > 1 ? marks[1] : 0; i < ents.size(); ++i)
        if (ents[i].name == name.val && ents[i].kind == kEntFn) declared = true;
    if (!declared) declare(name.val, kEntFn, kNone);
    push_scope();
    Vec<uint32_t> params;
    if (is(T::kVoid) && la(1).kind == T::kRParen) advance();
    while (!is(T::kRParen) && !dead) {
        Quals q;
        Token qt = cur();
        for (;; advance()) {
            const bool prec = relaxed() && (is(T::kLowp) || is(T::kMediump) || is(T::kHighp));
            if (is(T::kConst)) {
                if (q.konst || (q.q != Qual::kNone && !relaxed())) break;
                q.konst = true;
            } else if (is(T::kIn) || is(T::kOut) || is(T::kInout)) {
                if (q.q != Qual::kNone) break;
                qt = cur(), q.q = is(T::kIn) ? Qual::kIn : is(T::kOut) ? Qual::kOut : Qual::kInout;
            } else if (prec && !q.prec) {
                q.prec = true;
            } else {
                break;
            }
        }
        if (q.q == Qual::kNone) q.q = Qual::kIn;
        if (q.konst && q.q != Qual::kIn) error(qt, "const parameters must be 'in'");
        bool prec = false;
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
        if ((t.base == Base::kSampler || has_sampler(sh, t)) && q.q != Qual::kIn) error(qt, "sampler parameters must be 'in'");
        check_prec(t, prec || q.prec, tt);
        Symbol s;
        s.name = pname != kNone ? pname : sh.names.intern("", 0);
        s.type = t, s.qual = q.q, s.flags = kSymParam, s.line = pn.line;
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
        if (fn.name != name.val || fn.nparams != params.size()) continue;
        bool same = true;
        for (uint32_t i = 0; i < fn.nparams && same; ++i) same = sh.syms[sh.lists[fn.params + i]].type == sh.syms[params[i]].type;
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
    if (fid == kNone) {
        Function fn;
        fn.name = name.val, fn.ret = ret, fn.line = name.line;
        fn.params = list(params), fn.nparams = static_cast<uint32_t>(params.size());
        sh.fns.push(fn);
        fid = static_cast<uint32_t>(sh.fns.size() - 1);
    }
    sh.fns[fid].flags |= kFnVisible;
    if (str_eq(nm, "main") && !builtin) {
        if (ret.base != Base::kVoid || ret.arr() || !params.empty()) error(name, "main() must be 'void main()'");
        sh.main = fid;
    }
    if (!body || cur_fn != kNone) {
        if (body) error(name, "function definitions are not allowed inside functions");
        expect(T::kSemi, "expected ';' or function body");
        pop_scope();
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
    Quals q;
    if (!parse_quals(q)) {
        while (!is(T::kSemi) && !is(T::kEof)) advance();
        advance();
        return;
    }
    if (q.io && sh.v150() && is(T::kIdent) && la(1).kind == T::kLBrace) {
        if (q.q == Qual::kVarying || q.q == Qual::kGeomIn) return io_block(q);
        error(at, q.q == Qual::kAttribute ? "vertex shader inputs cannot be interface blocks" : "fragment shader outputs cannot be interface blocks");
    }
    if (q.q == Qual::kUniform && ext[kExtUbo]) {
        if (is(T::kIdent) && la(1).kind == T::kLBrace) {
            uniform_block(q);
            return;
        }
        if ((q.packing != Packing::kNone || q.major) && accept(T::kSemi)) {
            if (q.packing != Packing::kNone) def_packing = q.packing;
            if (q.major) def_major = q.major;
            return;
        }
    }
    if (q.layout && is(T::kSemi)) {
        advance();
        return stage_layout(q);
    }
    if (q.packing != Packing::kNone || q.major) error(at, "block layout qualifiers require a uniform block");
    if (q.offset != kNone || q.align != kNone) error(at, "layout(offset) and layout(align) require a uniform block");
    bool prec = false;
    const Type t = parse_type(prec);
    if (dead || t.err()) {
        if (!dead) {
            while (!is(T::kSemi) && !is(T::kEof)) advance();
            advance();
        }
        return;
    }
    if (is(T::kIdent) && la(1).kind == T::kLParen) {
        if (q.q != Qual::kNone || q.invariant || q.centroid || q.interp) error(at, "qualifiers are not allowed on functions");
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
        bool prec = false;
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
        bool prec = false;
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
    const uint32_t sel = expr();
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
            const uint32_t v = conditional();
            expect(T::kColon, "expected ':' after case label");
            if (dead) break;
            label_last = true;
            if (erroneous(v) || erroneous(sel)) continue;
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
        push_scope();
        const uint32_t th = statement(false);
        pop_scope();
        uint32_t el = kNone;
        if (accept(T::kElse)) {
            push_scope();
            el = statement(false);
            pop_scope();
        }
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
    while (!is(T::kEof) && !dead) {
        if (accept(T::kPragma)) continue;
        if (is(T::kReserved)) {
            syntax("reserved keyword");
            break;
        }
        external();
    }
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
        uint32_t found = kNone, n = 0;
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
            if (ok) found = g, ++n;
        }
        if (n == 1) to[f] = found, any = true;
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

bool compile(Stage stage, const char* src, size_t len, const Options& opt, Shader& out) {
    return compile_units(stage, &src, &len, 1, opt, out);
}

bool compile_units(Stage stage, const char* const* src, const size_t* len, uint32_t n, const Options& opt, Shader& out) {
    // Field-wise reset avoids a memset of a large temporary in freestanding builds
    out.ok = false, out.flags = 0, out.main = kNoSlot, out.prelude_syms = 0;
    out.log.reset(), out.names.pool.reset(), out.names.off.reset(), out.names.hash.reset();
    out.structs.reset(), out.members.reset(), out.syms.reset(), out.nodes.reset(), out.fns.reset();
    out.edges.reset(), out.lists.reset(), out.consts.reset(), out.globals.reset(), out.inits.reset();
    for (int k = 0; k < 2; ++k) out.per_vertex[k] = 0, out.per_vertex_bare[k] = false;
    for (uint32_t& s : out.xfb_stride) s = kNoSlot;
    out.blocks.reset(), out.io_blocks.reset(), out.gs_has_in = out.gs_has_out = false, out.gs_max_vertices = kNoSlot;
    out.stage = stage, out.opt = opt, out.es = opt.es;
    // Each unit is preprocessed on its own; the token streams follow each other, every one ending in EOF
    Vec<Token> toks;
    Vec<size_t> starts;
    Vec<uint32_t> ext, uext;
    uint16_t version = 0;
    bool ok = true;
    bool compat = false;
    for (uint32_t u = 0; u < n && ok; ++u) {
        out.version = opt.es ? 100 : 110;
        out.opt.compat = opt.compat;
        Vec<Token> ut;
        ok = preprocess(out, src[u], len[u], ut, uext) && starts.push(toks.size()) && toks.append(ut.data(), ut.size());
        if (!ok) break;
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
    Str pre;
    prelude_text(out, pre);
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
        if (ro) s.flags |= kSymReadOnly;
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
        if (s.io_block == kNone && s.qual != Qual::kVarying) continue;
        s.type = s.type.with_dim(sd, s.max_index >= 0 ? s.max_index + 1 : 1);
    }
    for (int k = 0; k < 2; ++k)
        if (out.per_vertex[k] && out.per_vertex_bare[k]) {
            log_str(out.log, "error: gl_PerVertex redeclared by only some shaders of the stage using it\n");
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
    out.ok = ok;
    return ok;
}

} // namespace gpu::shader::glsl
