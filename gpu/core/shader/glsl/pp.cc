// GLSL lexer and preprocessor: macros, conditionals, #version/#extension/#line, keyword classification
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/glsl/internal.h"

namespace gpu::shader::glsl {
namespace {

constexpr uint8_t kTokParam = 8;
constexpr uint32_t kMaxExpandTokens = 65536;

bool is_alpha(char c) { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_'; }
bool is_digit(char c) { return c >= '0' && c <= '9'; }
bool is_alnum(char c) { return is_alpha(c) || is_digit(c); }

struct Punct {
    const char* s;
    T t;
};
constexpr Punct kPuncts[] = {
    {"<<=", T::kShlAssign}, {">>=", T::kShrAssign}, {"<<", T::kShl},       {">>", T::kShr},
    {"<=", T::kLe},         {">=", T::kGe},         {"==", T::kEqEq},      {"!=", T::kNe},
    {"&&", T::kAndAnd},     {"||", T::kOrOr},       {"^^", T::kXorXor},    {"++", T::kInc},
    {"--", T::kDec},        {"+=", T::kAddAssign},  {"-=", T::kSubAssign}, {"*=", T::kMulAssign},
    {"/=", T::kDivAssign},  {"%=", T::kModAssign},  {"&=", T::kAndAssign}, {"|=", T::kOrAssign},
    {"^=", T::kXorAssign},  {"(", T::kLParen},      {")", T::kRParen},     {"[", T::kLBracket},
    {"]", T::kRBracket},    {"{", T::kLBrace},      {"}", T::kRBrace},     {".", T::kDot},
    {",", T::kComma},       {":", T::kColon},       {";", T::kSemi},       {"?", T::kQuestion},
    {"+", T::kPlus},        {"-", T::kMinus},       {"*", T::kStar},       {"/", T::kSlash},
    {"%", T::kPercent},     {"<", T::kLt},          {">", T::kGt},         {"!", T::kBang},
    {"~", T::kTilde},       {"&", T::kAmp},         {"|", T::kPipe},       {"^", T::kCaret},
    {"=", T::kAssign},      {"##", T::kPaste},      {"#", T::kHash},
};

struct Kw {
    const char* s;
    T t;
    uint8_t avail; // 0 = all; kAv* restrictions
};
constexpr uint8_t kKw120Es = 8; // 1.20 or ES
constexpr uint8_t kKwEs = 16;    // ES and 1.30; desktop GLSL 1.10 identifiers, 1.20 reserved words
constexpr uint8_t kKw130 = 32;   // 1.30
constexpr Kw kKws[] = {
    {"attribute", T::kAttribute, 0}, {"const", T::kConst, 0},       {"uniform", T::kUniform, 0},
    {"varying", T::kVarying, 0},     {"centroid", T::kCentroid, kAv120}, {"invariant", T::kInvariant, kKw120Es},
    {"break", T::kBreak, 0},         {"continue", T::kContinue, 0}, {"do", T::kDo, 0},
    {"for", T::kFor, 0},             {"while", T::kWhile, 0},       {"if", T::kIf, 0},
    {"else", T::kElse, 0},           {"in", T::kIn, 0},             {"out", T::kOut, 0},
    {"inout", T::kInout, 0},         {"true", T::kTrue, 0},         {"false", T::kFalse, 0},
    {"discard", T::kDiscard, 0},     {"return", T::kReturn, 0},     {"struct", T::kStruct, 0},
    {"void", T::kVoid, 0},           {"precision", T::kPrecision, kKwEs}, {"lowp", T::kLowp, kKwEs},
    {"mediump", T::kMediump, kKwEs}, {"highp", T::kHighp, kKwEs},
    {"flat", T::kFlat, kKw130},      {"smooth", T::kSmooth, kKw130}, {"noperspective", T::kNoPerspective, kKw130},
    {"switch", T::kSwitch, kKw130},  {"case", T::kCase, kKw130},    {"default", T::kDefault, kKw130},
};
constexpr const char* kReservedWords[] = {
    "asm",    "class",  "union",  "enum",   "typedef", "template", "this",   "packed",    "goto",
    "switch", "default", "inline", "noinline", "volatile", "public", "static", "extern",  "external",
    "interface", "long", "short", "double", "half",   "fixed",  "unsigned", "input",   "output",
    "hvec2",  "hvec3",  "hvec4",  "dvec2",  "dvec3",  "dvec4",  "fvec2",  "fvec3",   "fvec4",
    "sampler3DRect", "sizeof", "cast", "namespace", "using",
};
constexpr const char* kReserved130[] = {
    "common", "partition", "active", "superp", "filter", "row_major", "samplerBuffer",
    "image1D", "image2D", "image3D", "imageCube", "iimage1D", "iimage2D", "iimage3D", "iimageCube",
    "uimage1D", "uimage2D", "uimage3D", "uimageCube", "image1DArray", "image2DArray", "iimage1DArray", "iimage2DArray",
    "uimage1DArray", "uimage2DArray", "image1DShadow", "image2DShadow", "image1DArrayShadow", "image2DArrayShadow",
    "imageBuffer", "iimageBuffer", "uimageBuffer",
};
// Reserved by GLSL ES 3.00 and 3.10 besides kReservedWords (but packed); volatile to writeonly are keywords of 3.10
constexpr const char* kReservedEs3[] = {
    "attribute", "varying", "noperspective", "resource", "patch", "sample", "subroutine", "common", "partition", "active", "superp", "filter",
};
constexpr const char* kReservedEs300[] = {"coherent", "restrict", "readonly", "writeonly"};
constexpr uint32_t kMaxName = 1024; // characters of a name in GLSL ES 3.00
// Extensions that make 'layout' a keyword
constexpr uint32_t kLayoutExts[] = {kExtExplicitAttribLoc, kExtUniformLoc, kExtUbo, kExtFragCoord, kExt420Pack,
                                    kExtConsDepth, kExtAmdConsDepth, kExtSeparate, kExtEnhanced, kExtSsbo, kExtCounters, kExtImages,
                                    kExtCompute, kExtTess};
// Keywords that come with an extension
struct ExtKw {
    const char* s;
    T t;
    uint32_t ext[2];
};
constexpr ExtKw kExtKws[] = {
    {"buffer", T::kBuffer, {kExtSsbo, kExtSsbo}},       {"shared", T::kShared, {kExtCompute, kExtCompute}},
    {"coherent", T::kCoherent, {kExtSsbo, kExtImages}}, {"volatile", T::kVolatile, {kExtSsbo, kExtImages}},
    {"restrict", T::kRestrict, {kExtSsbo, kExtImages}}, {"readonly", T::kReadOnly, {kExtSsbo, kExtImages}},
    {"writeonly", T::kWriteOnly, {kExtSsbo, kExtImages}}, {"patch", T::kPatch, {kExtTess, kExtTess}},
    {"sample", T::kSample, {kExtGpuShader5, kExtGpuShader5}}, {"precise", T::kPrecise, {kExtGpuShader5, kExtGpuShader5}},
    {"subroutine", T::kSubroutine, {kExtSubroutine, kExtSubroutine}},
};
constexpr uint32_t kNumExtKws = sizeof(kExtKws) / sizeof(kExtKws[0]);
constexpr const char* kExtNames[] = {"GL_ARB_texture_rectangle", "GL_OES_standard_derivatives", "GL_ARB_draw_buffers",
                                     "GL_ARB_draw_instanced", "GL_EXT_texture_array", "GL_ARB_shader_texture_lod",
                                     "GL_ARB_explicit_attrib_location", "GL_ARB_texture_multisample",
                                     "GL_ARB_uniform_buffer_object", "GL_ARB_fragment_coord_conventions", "GL_ARB_compatibility",
                                     "GL_ARB_shader_bit_encoding", "GL_ARB_texture_gather", "GL_ARB_texture_query_lod",
                                     "GL_ARB_texture_query_levels", "GL_ARB_texture_cube_map_array", "GL_ARB_explicit_uniform_location",
                                     "GL_ARB_shading_language_packing", "GL_ARB_arrays_of_arrays", "GL_ARB_sample_shading",
                                     "GL_ARB_shading_language_420pack", "GL_ARB_conservative_depth", "GL_AMD_conservative_depth",
                                     "GL_ARB_separate_shader_objects", "GL_ARB_enhanced_layouts", "GL_ARB_shader_draw_parameters",
                                     "GL_ARB_viewport_array", "GL_ARB_fragment_layer_viewport", "GL_AMD_vertex_shader_layer",
                                     "GL_AMD_vertex_shader_viewport_index", "GL_ARB_cull_distance",
                                     "GL_ARB_shader_storage_buffer_object", "GL_ARB_shader_atomic_counters", "GL_ARB_shader_atomic_counter_ops",
                                     "GL_ARB_shader_image_load_store", "GL_ARB_shader_image_size", "GL_ARB_compute_shader",
                                     "GL_ARB_tessellation_shader", "GL_ARB_gpu_shader5", "GL_EXT_gpu_shader4",
                                     "GL_ARB_shader_subroutine", "GL_ARB_derivative_control", "GL_ARB_shader_texture_image_samples",
                                     "GL_ARB_shader_group_vote", "GL_ARB_ES3_1_compatibility", "GL_ARB_shader_precision"};
static_assert(sizeof(kExtNames) / sizeof(kExtNames[0]) == kNumExt);

struct Lexer {
    Shader& sh;
    const char* s;
    size_t n, i = 0;
    uint32_t line = 1, col = 1;
    bool ok = true;
    const uint32_t* join = nullptr; // offsets of removed line continuations
    size_t njoin = 0;

    void error(uint32_t l, uint32_t c, const char* m) {
        diag(sh.log, true, 0, l, c, m);
        ok = false;
    }
    void adv(size_t k = 1) { i += k, col += static_cast<uint32_t>(k); }
    bool nl_at(size_t k) const { return k < n && (s[k] == '\n' || s[k] == '\r'); }
    void newline() {
        if (s[i] == '\r' && i + 1 < n && s[i + 1] == '\n') ++i;
        ++i, ++line, col = 1;
    }

    bool number(Token& t);
    bool run(Vec<Token>& out);
};

// Decimal mantissa * 10^exp rounded through double precision
float make_float(double mant, int32_t exp) {
    double p = 1.0, b = 10.0;
    uint32_t e = static_cast<uint32_t>(exp < 0 ? -exp : exp);
    if (e > 400) e = 400;
    while (e) {
        if (e & 1) p *= b;
        b *= b, e >>= 1;
    }
    return static_cast<float>(exp < 0 ? mant / p : mant * p);
}

bool Lexer::number(Token& t) {
    const uint32_t l = line, c = col;
    bool overflow = false;
    if (s[i] == '0' && i + 1 < n && (s[i + 1] == 'x' || s[i + 1] == 'X')) {
        adv(2);
        uint64_t v = 0;
        size_t digits = 0;
        for (; i < n; adv(), ++digits) {
            const char ch = s[i];
            uint32_t d;
            if (is_digit(ch)) d = static_cast<uint32_t>(ch - '0');
            else if (ch >= 'a' && ch <= 'f') d = static_cast<uint32_t>(ch - 'a' + 10);
            else if (ch >= 'A' && ch <= 'F') d = static_cast<uint32_t>(ch - 'A' + 10);
            else break;
            v = v * 16 + d;
            if (v > 0xffffffffu) overflow = true, v = 0xffffffffu;
        }
        if (!digits) error(l, c, "invalid hexadecimal constant");
        t.kind = T::kIntLit, t.val = static_cast<uint32_t>(v);
    } else {
        const size_t start = i;
        while (i < n && is_digit(s[i])) adv();
        bool flt = false;
        if (i < n && s[i] == '.') flt = true;
        if (i < n && (s[i] == 'e' || s[i] == 'E')) {
            const size_t k = i + 1 + (i + 1 < n && (s[i + 1] == '+' || s[i + 1] == '-'));
            if (k < n && is_digit(s[k])) flt = true;
        }
        if (flt) {
            double mant = 0.0;
            int32_t exp = 0, sig = 0;
            auto digit = [&](char ch, bool frac) {
                if (sig < 18) {
                    mant = mant * 10.0 + (ch - '0');
                    if (mant > 0.0) ++sig;
                    if (frac) --exp;
                } else if (!frac) {
                    ++exp;
                }
            };
            for (size_t k = start; k < i; ++k) digit(s[k], false);
            if (i < n && s[i] == '.') {
                adv();
                while (i < n && is_digit(s[i])) digit(s[i], true), adv();
            }
            if (i < n && (s[i] == 'e' || s[i] == 'E')) {
                adv();
                bool neg = false;
                if (i < n && (s[i] == '+' || s[i] == '-')) neg = s[i] == '-', adv();
                if (i >= n || !is_digit(s[i])) error(l, c, "invalid exponent in floating-point constant");
                int32_t e = 0;
                while (i < n && is_digit(s[i])) {
                    if (e < 100000) e = e * 10 + (s[i] - '0');
                    adv();
                }
                exp += neg ? -e : e;
            }
            if (i < n && (s[i] == 'f' || s[i] == 'F')) adv();
            t.kind = T::kFloatLit, t.val = f2u(make_float(mant, exp));
        } else {
            uint64_t v = 0;
            const bool octal = s[start] == '0' && i - start > 1;
            for (size_t k = start; k < i; ++k) {
                if (octal && s[k] > '7') error(l, c, "invalid digit in octal constant");
                v = v * (octal ? 8 : 10) + static_cast<uint32_t>(s[k] - '0');
                if (v > 0xffffffffu) overflow = true, v = 0xffffffffu;
            }
            t.kind = T::kIntLit, t.val = static_cast<uint32_t>(v);
        }
    }
    if (overflow) error(l, c, "integer constant overflow");
    if (t.kind == T::kIntLit && i < n && (s[i] == 'u' || s[i] == 'U')) t.flags |= kTokUint, adv();
    if (i < n && is_alnum(s[i])) {
        error(l, c, "invalid suffix on numeric constant");
        while (i < n && is_alnum(s[i])) adv();
    }
    return true;
}

bool Lexer::run(Vec<Token>& out) {
    uint8_t flags = kTokBol;
    while (i < n) {
        for (; njoin && *join <= i; ++join, --njoin) ++line, col = static_cast<uint32_t>(i) - *join + 1u;
        const char ch = s[i];
        if (ch == '\n' || ch == '\r') {
            Token t;
            t.kind = T::kNewline, t.line = line, t.col = col, t.off = static_cast<uint32_t>(i);
            out.push(t);
            newline();
            flags = kTokBol;
            continue;
        }
        if (ch == ' ' || ch == '\t' || ch == '\f' || ch == '\v') {
            adv(), flags |= kTokSpace;
            continue;
        }
        if (ch == '/' && i + 1 < n && s[i + 1] == '/') {
            while (i < n && !nl_at(i)) adv();
            flags |= kTokSpace;
            continue;
        }
        if (ch == '/' && i + 1 < n && s[i + 1] == '*') {
            const uint32_t l = line, c = col;
            adv(2);
            while (i < n && !(s[i] == '*' && i + 1 < n && s[i + 1] == '/')) {
                if (nl_at(i)) newline();
                else adv();
            }
            if (i >= n) error(l, c, "unterminated comment");
            else adv(2);
            flags |= kTokSpace;
            continue;
        }
        Token t;
        t.line = line, t.col = col, t.flags = flags, t.off = static_cast<uint32_t>(i);
        flags = 0;
        if (is_alpha(ch)) {
            const size_t st = i;
            while (i < n && is_alnum(s[i])) adv();
            t.kind = T::kIdent;
            t.val = sh.names.intern(s + st, i - st);
            if (t.val == kNoSlot) return false;
        } else if (is_digit(ch) || (ch == '.' && i + 1 < n && is_digit(s[i + 1]))) {
            number(t);
        } else {
            t.kind = T::kOther;
            for (const Punct& p : kPuncts) {
                size_t k = 0;
                while (p.s[k] && i + k < n && s[i + k] == p.s[k]) ++k;
                if (!p.s[k]) {
                    t.kind = p.t;
                    adv(k);
                    break;
                }
            }
            if (t.kind == T::kOther) t.val = static_cast<uint8_t>(ch), adv();
        }
        t.len = static_cast<uint32_t>(i) - t.off;
        out.push(t);
    }
    Token e;
    e.kind = T::kNewline, e.line = line, e.col = col, e.off = static_cast<uint32_t>(n);
    out.push(e);
    return ok && !out.failed();
}

struct Macro {
    uint32_t name = 0;
    bool func = false, defined = false, predef = false, paste = false;
    uint8_t dynamic = 0; // 1 __LINE__, 2 __FILE__
    uint32_t nparams = 0, params = 0, body = 0, nbody = 0;
    int32_t disabled = 0;
};

struct Cond {
    bool active, taken, seen_else;
};

struct Pp;

// Macro expander over the raw line source (main) or a token list (argument pre-expansion)
struct Exp {
    explicit Exp(Pp& p) : pp(p) {}
    Pp& pp;
    const Token* src = nullptr;
    size_t n = 0, i = 0;
    bool main = false;
    Vec<Token> stack;
    bool fetch(Token& t);
    bool peek_lparen();
    bool next(Token& t);
};

struct Pp {
    Pp(Shader& s, const char* t, size_t n, Vec<uint32_t>& e) : sh(s), src(t), len(n), ext(e), ctx_compat(s.opt.compat) {}
    Shader& sh;
    const char* src;
    size_t len;
    Vec<uint32_t>& ext;
    const bool ctx_compat;       // the context has the fixed-function built-ins
    bool profile_compat = false; // #version N compatibility
    Vec<Token> raw;
    Vec<char> spliced;   // the source without line continuations
    Vec<uint32_t> joins; // where they were
    size_t pos = 0;
    Vec<Macro> macros;
    Vec<uint32_t> macro_of; // per name id
    Vec<Token> bodies;
    Vec<uint32_t> params;
    Vec<Cond> conds;
    Vec<uint16_t> kw_of; // per name id: T | type index << 8, 0 = identifier
    Vec<uint8_t> gs4_of; // per name id: a keyword of this version only with GL_EXT_gpu_shader4
    uint32_t layout_id = kNoSlot; // name id of 'layout' (desktop)
    uint32_t ext_kw[kNumExtKws];  // and of kExtKws
    uint32_t unsigned_id = kNoSlot; // 'unsigned int' of GL_EXT_gpu_shader4
    Token unsigned_at{};
    bool unsigned_pending = false;
    bool ok = true, any_token = false, version_set = false;
    uint32_t expanded = 0;
    int32_t line_off = 0;
    uint16_t file = 0;

    uint32_t lline(const Token& t) const { return static_cast<uint32_t>(static_cast<int32_t>(t.line) + line_off); }
    void error(const Token& t, const char* m) {
        diag(sh.log, true, file, lline(t), t.col, m);
        ok = false;
    }
    void warn(const Token& t, const char* m) { diag(sh.log, false, file, lline(t), t.col, m); }
    uint32_t name(const char* s) {
        size_t k = 0;
        while (s[k]) ++k;
        return sh.names.intern(s, k);
    }
    Macro* find(uint32_t nm) {
        if (nm >= macro_of.size() || macro_of[nm] == kNone) return nullptr;
        Macro& m = macros[macro_of[nm]];
        return m.defined ? &m : nullptr;
    }
    Macro* add(uint32_t nm) {
        if (nm >= macro_of.size()) {
            const size_t old = macro_of.size();
            if (!macro_of.resize(nm + 1)) return nullptr;
            for (size_t k = old; k <= nm; ++k) macro_of[k] = kNone;
        }
        if (macro_of[nm] == kNone) {
            Macro m;
            m.name = nm;
            if (!macros.push(m)) return nullptr;
            macro_of[nm] = static_cast<uint32_t>(macros.size() - 1);
        }
        return &macros[macro_of[nm]];
    }
    void predefine(const char* nm, uint32_t value, uint8_t dynamic = 0) {
        Macro* m = add(name(nm));
        if (!m) return;
        m->defined = m->predef = true, m->dynamic = dynamic;
        m->body = static_cast<uint32_t>(bodies.size()), m->nbody = dynamic ? 0 : 1;
        if (!dynamic) {
            Token t;
            t.kind = T::kIntLit, t.val = value;
            bodies.push(t);
        }
    }

    bool run(Vec<Token>& out);
    void directive(Vec<Token>& out);
    void line_tokens(Vec<Token>& line);
    void do_define(const Token* t, size_t n);
    void do_if(const Token* t, size_t n);
    void do_version(const Token* t, size_t n);
    void do_extension(const Token* t, size_t n);
    bool in_version(uint32_t id) const;
    bool unsupported(uint32_t id) const;
    bool splice();
    void do_line(const Token* t, size_t n);
    bool eval_expr(const Token* t, size_t n, int32_t& v);
    void expand(const Token* t, size_t n, Vec<Token>& out);
    void emit(const Token& t, Vec<Token>& out);
    void init_keywords();
    void init_es3_keywords();
    void set_keyword(const char* s, uint16_t v);
    bool long_name(const Token& t);
    bool gs4_type(const Type& t, uint8_t av) const;
    uint32_t uint_kw() const;
    bool v130() const { return !sh.es && sh.version >= 130; }
    bool int130() const { return v130() || ext[kExtGpuShader4]; } // integer types and operators
    void spell(const Token& t, Str& s) const;
    bool join(Token& a, const Token& b, const Token& at);
    bool paste(const Macro& m, const Vec<Token>* const* args, const Vec<uint32_t>* const* bounds, const Token& at, Vec<Token>& out);
};

bool Exp::fetch(Token& t) {
    if (!stack.empty()) {
        t = stack.back();
        stack.pop();
        return true;
    }
    if (main) {
        if (pp.pos >= pp.raw.size()) return false;
        t = pp.raw[pp.pos++];
        return true;
    }
    if (i >= n) return false;
    t = src[i++];
    return true;
}

// True if the next significant token is '(' (crossing newlines unless a directive follows)
bool Exp::peek_lparen() {
    for (size_t k = stack.size(); k-- > 0;) {
        if (stack[k].kind == T::kEndMacro) continue;
        return stack[k].kind == T::kLParen;
    }
    if (!main) {
        for (size_t k = i; k < n; ++k)
            if (src[k].kind != T::kEndMacro) return src[k].kind == T::kLParen;
        return false;
    }
    for (size_t k = pp.pos; k < pp.raw.size(); ++k) {
        if (pp.raw[k].kind == T::kNewline) {
            if (k + 1 < pp.raw.size() && pp.raw[k + 1].kind == T::kHash) return false;
            continue;
        }
        return pp.raw[k].kind == T::kLParen;
    }
    return false;
}

bool Exp::next(Token& t) {
    for (;;) {
        if (!pp.ok || !fetch(t)) return false;
        if (t.kind == T::kEndMacro) {
            --pp.macros[t.val].disabled;
            continue;
        }
        if (t.kind != T::kIdent || (t.flags & kTokPainted)) return true;
        Macro* mp = pp.find(t.val);
        if (!mp) return true;
        if (mp->disabled > 0) {
            t.flags |= kTokPainted;
            return true;
        }
        if (mp->dynamic) {
            const uint32_t v = mp->dynamic == 1 ? pp.lline(t) : pp.file;
            t.kind = T::kIntLit, t.val = v;
            return true;
        }
        const uint32_t mid = pp.macro_of[t.val];
        Vec<Token> args;      // expanded arguments, concatenated
        Vec<uint32_t> bounds; // start of each argument in args
        Vec<Token> raw;       // arguments as written, the operands of ##
        Vec<uint32_t> rbounds;
        if (pp.macros[mid].func) {
            if (!peek_lparen()) return true;
            Token u;
            while (fetch(u) && u.kind != T::kLParen) {
                if (u.kind == T::kEndMacro) --pp.macros[u.val].disabled;
            }
            Vec<Token> cur;
            int depth = 0;
            bool closed = false;
            auto finish_arg = [&]() {
                bounds.push(static_cast<uint32_t>(args.size())), rbounds.push(static_cast<uint32_t>(raw.size()));
                raw.append(cur.data(), cur.size());
                Exp sub(pp);
                sub.src = cur.data(), sub.n = cur.size();
                Token e;
                while (sub.next(e)) args.push(e);
                cur.clear();
            };
            while (fetch(u)) {
                if (u.kind == T::kEndMacro) {
                    --pp.macros[u.val].disabled;
                    continue;
                }
                if (u.kind == T::kNewline) {
                    if (main && pp.pos < pp.raw.size() && pp.raw[pp.pos].kind == T::kHash) break;
                    continue;
                }
                if (u.kind == T::kLParen) ++depth;
                if (u.kind == T::kRParen && depth-- == 0) {
                    closed = true;
                    break;
                }
                if (u.kind == T::kComma && depth == 0) {
                    finish_arg();
                    if (!pp.ok) return false;
                    continue;
                }
                cur.push(u);
            }
            if (!closed) {
                pp.error(t, "unterminated macro invocation");
                return false;
            }
            finish_arg();
            if (!pp.ok) return false;
            const Macro& m = pp.macros[mid];
            const uint32_t nargs = static_cast<uint32_t>(bounds.size());
            const bool empty_ok = m.nparams == 0 && nargs == 1 && args.empty();
            if (nargs != m.nparams && !empty_ok) {
                pp.error(t, "wrong number of macro arguments");
                return false;
            }
        }
        const Macro& m = pp.macros[mid];
        Token end;
        end.kind = T::kEndMacro, end.val = mid;
        stack.push(end);
        if (m.paste) {
            const Vec<Token>* av[2] = {&raw, &args};
            const Vec<uint32_t>* bv[2] = {&rbounds, &bounds};
            Vec<Token> rep;
            if (!pp.paste(m, av, bv, t, rep)) return false;
            for (size_t k = rep.size(); k-- > 0;) stack.push(rep[k]);
            ++pp.macros[mid].disabled;
            continue;
        }
        for (uint32_t k = m.nbody; k-- > 0;) {
            Token b = pp.bodies[m.body + k];
            if (b.flags & kTokParam) {
                const uint32_t a = b.val;
                const uint32_t st = bounds[a], en = a + 1 < bounds.size() ? bounds[a + 1] : static_cast<uint32_t>(args.size());
                for (uint32_t j = en; j-- > st;) {
                    if (++pp.expanded > kMaxExpandTokens) {
                        pp.error(t, "macro expansion token limit exceeded");
                        return false;
                    }
                    Token x = args[j];
                    x.line = t.line, x.col = t.col;
                    stack.push(x);
                }
                continue;
            }
            if (++pp.expanded > kMaxExpandTokens) {
                pp.error(t, "macro expansion token limit exceeded");
                return false;
            }
            b.line = t.line, b.col = t.col;
            stack.push(b);
        }
        ++pp.macros[mid].disabled;
    }
}

void Pp::spell(const Token& t, Str& s) const {
    if (t.text != kNone) s << sh.names.str(t.text);
    else if (t.kind == T::kIdent) s << sh.names.str(t.val);
    else if (t.len) s.put(src + t.off, t.len);
    else s << t.val; // value of a predefined macro
}

// a ## b: the concatenated spelling must form one token
bool Pp::join(Token& a, const Token& b, const Token& at) {
    Str s;
    spell(a, s), spell(b, s);
    Lexer lx{sh, s.v.data(), s.v.size()};
    lx.line = at.line, lx.col = at.col;
    Vec<Token> r;
    if (!lx.run(r) || r.size() != 2) {
        Str m;
        m << "pasting forms '" << s.c_str() << "', which is not a valid token";
        error(at, m.c_str());
        return false;
    }
    const uint8_t space = a.flags & kTokSpace;
    a = r[0];
    a.flags = static_cast<uint8_t>((a.flags & kTokUint) | space);
    a.len = 0, a.text = sh.names.intern(s.v.data(), s.v.size());
    a.line = at.line, a.col = at.col;
    return a.text != kNoSlot;
}

// Replacement list of a macro with ## operators. args/bounds [0] hold the arguments as written, the form ## uses,
// [1] the expanded ones.
bool Pp::paste(const Macro& m, const Vec<Token>* const* args, const Vec<uint32_t>* const* bounds, const Token& at, Vec<Token>& out) {
    bool empty = true; // the operand to the left of a following ## has no tokens
    for (uint32_t k = 0; k < m.nbody; ++k) {
        const bool op = bodies[m.body + k].kind == T::kPaste;
        if (op) ++k;
        const Token b = bodies[m.body + k];
        const bool raw_arg = op || (k + 1 < m.nbody && bodies[m.body + k + 1].kind == T::kPaste);
        const Token* p = &b;
        uint32_t n = 1;
        if (b.flags & kTokParam) {
            const Vec<Token>& a = *args[!raw_arg];
            const Vec<uint32_t>& bd = *bounds[!raw_arg];
            const uint32_t st = bd[b.val], en = b.val + 1 < bd.size() ? bd[b.val + 1] : static_cast<uint32_t>(a.size());
            p = a.data() + st, n = en - st;
        }
        expanded += n;
        if (expanded > kMaxExpandTokens) {
            error(at, "macro expansion token limit exceeded");
            return false;
        }
        uint32_t i = 0;
        if (op && !empty && n && !join(out.back(), p[i++], at)) return false;
        for (; i < n; ++i) {
            Token x = p[i];
            x.line = at.line, x.col = at.col;
            out.push(x);
        }
        empty = (!op || empty) && !n;
    }
    return !out.failed();
}

void Pp::set_keyword(const char* s, uint16_t v) {
    const uint32_t id = name(s);
    if (id == kNoSlot) return;
    if (id >= kw_of.size()) kw_of.resize(id + 1);
    if (id < kw_of.size()) kw_of[id] = v;
}

// GLSL ES 3.00 section 3.8, GLSL ES 3.10 section 3.7
void Pp::init_es3_keywords() {
    constexpr uint16_t kRes = static_cast<uint16_t>(T::kReserved);
    const bool v310 = sh.es3 >= 310;
    for (const char* r : kReservedWords) set_keyword(r, str_eq(r, "packed") ? 0 : kRes);
    for (const char* r : kReservedEs3) set_keyword(r, kRes);
    for (const char* r : kReservedEs300) set_keyword(r, v310 ? 0 : kRes);
    if (v310) set_keyword("precise", kRes), set_keyword("volatile", 0);
    for (const Kw& k : kKws)
        if (k.t != T::kAttribute && k.t != T::kVarying && k.t != T::kNoPerspective) set_keyword(k.s, static_cast<uint16_t>(k.t));
    layout_id = name("layout");
    for (uint32_t k = 0; k < kNumExtKws; ++k) ext_kw[k] = v310 ? name(kExtKws[k].s) : kNoSlot;
    constexpr uint32_t kSamps = 1u << uint32_t(Samp::k2D) | 1u << uint32_t(Samp::k3D) | 1u << uint32_t(Samp::kCube) | 1u << uint32_t(Samp::k2DArray);
    constexpr uint32_t kShadows = 1u << uint32_t(Samp::k2DShadow) | 1u << uint32_t(Samp::kCubeShadow) | 1u << uint32_t(Samp::k2DArrayShadow);
    for (uint32_t k = 0; k < kNumTypeKws; ++k) {
        const Type& t = kTypeKws[k].type;
        const uint32_t s = 1u << static_cast<uint32_t>(t.samp);
        bool known = true, reserved = true;
        if (t.base == Base::kSampler) known = s & (kSamps | kShadows) || (v310 && t.samp == Samp::k2DMS), reserved = t.samp != Samp::kCubeArray && t.samp != Samp::kCubeArrayShadow;
        if (t.base == Base::kImage) known = v310 && s & kSamps, reserved = kTypeKws[k].avail & kAvReserved;
        if (t.base == Base::kAtomic) known = v310;
        set_keyword(kTypeKws[k].name, known ? static_cast<uint16_t>(static_cast<uint16_t>(T::kTypeName) | k << 8) : reserved ? kRes : 0);
    }
}

bool Pp::long_name(const Token& t) {
    if (!sh.es3 || t.kind != T::kIdent) return false;
    const char* s = sh.names.str(t.val);
    uint32_t n = 0;
    while (n <= kMaxName && s[n]) ++n;
    if (n <= kMaxName) return false;
    error(t, "name of more than 1024 characters");
    return true;
}

void Pp::init_keywords() {
    if (sh.es3) return init_es3_keywords();
    auto set = [&](const char* s, uint16_t v) { set_keyword(s, v); };
    const bool es = sh.es, v120 = !es && sh.version >= 120, v13 = v130(), v14 = sh.v140();
    for (const char* r : kReservedWords) set(r, static_cast<uint16_t>(T::kReserved));
    if (v13)
        for (const char* r : kReserved130) set(r, static_cast<uint16_t>(T::kReserved));
    for (const Kw& k : kKws) {
        if (k.avail == kAv120 && !v120) continue;
        if (k.avail == kKw120Es && !v120 && !es) continue;
        if (k.avail == kKw130 && !v13) continue;
        if (k.avail == kKwEs && !es && !v13) {
            if (v120) set(k.s, static_cast<uint16_t>(T::kReserved));
            continue;
        }
        set(k.s, static_cast<uint16_t>(k.t));
    }
    layout_id = sh.es ? kNoSlot : name("layout");
    for (uint32_t k = 0; k < kNumExtKws; ++k) ext_kw[k] = sh.es ? kNoSlot : name(kExtKws[k].s);
    // GL_EXT_gpu_shader4 brings these 1.30 words to GLSL 1.10 and 1.20 from its #extension on
    const bool gs4 = !es && !v13 && !unsupported(kExtGpuShader4);
    auto set_gs4 = [&](const char* s, uint16_t v) {
        const uint32_t id = name(s);
        set(s, v);
        if (id == kNoSlot) return;
        if (id >= gs4_of.size()) gs4_of.resize(id + 1);
        if (id < gs4_of.size()) gs4_of[id] = 1;
    };
    if (gs4) {
        set_gs4("flat", static_cast<uint16_t>(T::kFlat)), set_gs4("noperspective", static_cast<uint16_t>(T::kNoPerspective));
        if (!v120) set_gs4("centroid", static_cast<uint16_t>(T::kCentroid));
        unsigned_id = name("unsigned");
    }
    for (uint32_t k = 0; k < kNumTypeKws; ++k) {
        const uint8_t av = kTypeKws[k].avail;
        const bool ok_ = es ? (av & kAvEs) : ((av & kAvDesktop) && (!(av & kAv120) || v120) && (!(av & kAv130) || v13) && (!(av & kAv140) || v14));
        const uint16_t v = static_cast<uint16_t>(static_cast<uint16_t>(T::kTypeName) | k << 8);
        if (ok_) set(kTypeKws[k].name, v);
        else if (es && !(av & (kAv130 | kAv140))) set(kTypeKws[k].name, static_cast<uint16_t>(T::kReserved));
        else if (gs4 && gs4_type(kTypeKws[k].type, av)) set_gs4(kTypeKws[k].name, v);
    }
}

// The 1.30 and 1.40 types of GL_EXT_gpu_shader4 (Mesa glsl_lexer.ll): unsigned integers and the integer, cube shadow and
// buffer samplers; buffer samplers need buffer textures (#version 140)
uint32_t Pp::uint_kw() const {
    uint32_t k = 0;
    while (k < kNumTypeKws && !str_eq(kTypeKws[k].name, "uint")) ++k;
    return k;
}

bool Pp::gs4_type(const Type& t, uint8_t av) const {
    if (!(av & (kAv130 | kAv140))) return false;
    if (t.base != Base::kSampler) return true;
    if (t.samp == Samp::k2DMS || t.samp == Samp::k2DMSArray || t.samp == Samp::kCubeArray) return false;
    if (t.samp == Samp::kBuffer) return sh.opt.max_version >= 140;
    return true;
}

void Pp::emit(const Token& in, Vec<Token>& out) {
    Token t = in;
    t.line = lline(in), t.file = file;
    if (unsigned_pending) {
        unsigned_pending = false;
        if (t.kind != T::kIdent || !str_eq(sh.names.str(t.val), "int")) {
            error(unsigned_at, "'unsigned' must be followed by 'int'");
            return;
        }
        t = unsigned_at, t.kind = T::kTypeName, t.val = uint_kw();
        out.push(t);
        return;
    }
    if (t.kind == T::kIdent && t.val == unsigned_id && ext[kExtGpuShader4]) {
        unsigned_pending = true, unsigned_at = t;
        return;
    }
    const bool gated = t.kind == T::kIdent && t.val < gs4_of.size() && gs4_of[t.val] && !ext[kExtGpuShader4];
    if (t.kind == T::kIdent && t.val < kw_of.size() && kw_of[t.val] && !gated) {
        const uint16_t k = kw_of[t.val];
        const T kind = static_cast<T>(k & 0xff);
        const Type ty = kind == T::kTypeName ? kTypeKws[k >> 8].type : Type{};
        const bool rect = ty.base == Base::kSampler && (ty.samp == Samp::k2DRect || ty.samp == Samp::k2DRectShadow);
        const bool ms = ty.base == Base::kSampler && (ty.samp == Samp::k2DMS || ty.samp == Samp::k2DMSArray);
        const bool arr = ty.base == Base::kSampler && ty.samp >= Samp::k1DArray && ty.samp <= Samp::k2DArrayShadow;
        const bool cube_arr = ty.base == Base::kSampler && (ty.samp == Samp::kCubeArray || ty.samp == Samp::kCubeArrayShadow);
        if ((!cube_arr || ext[kExtCubeArray]) && (!rect || ext[kExtTexRect]) && (!ms || ext[kExtTexMs]) && (!arr || ext[kExtTexArray] || v130() || (ext[kExtGpuShader4] && sh.opt.texture_array))) {
            t.kind = kind;
            if (t.kind == T::kTypeName) t.val = k >> 8;
        }
        if ((ty.base == Base::kImage && !ext[kExtImages]) || (ty.base == Base::kAtomic && !ext[kExtCounters]))
            t.kind = kTypeKws[k >> 8].avail & kAvReserved ? T::kReserved : T::kIdent, t.val = in.val;
    }
    if (t.kind == T::kIdent || t.kind == T::kReserved)
        for (uint32_t k = 0; k < kNumExtKws; ++k)
            if (t.val == ext_kw[k] && (ext[kExtKws[k].ext[0]] || ext[kExtKws[k].ext[1]])) t.kind = kExtKws[k].t;
    // GL_ARB_explicit_attrib_location: 'layout' and global 'in' / 'out' from the #extension on
    if (t.kind == T::kIdent && t.val == layout_id)
        for (const uint32_t e : kLayoutExts)
            if (ext[e]) t.kind = T::kLayout;
    if (ext[kExtExplicitAttribLoc] || ext[kExtFragCoord] || ext[kExtSeparate] || ext[kExtConsDepth] || ext[kExtAmdConsDepth]) {
        if (t.kind == T::kIn || t.kind == T::kOut) t.flags |= kTokIo;
    }
    if (t.flags & kTokUint) {
        if (!int130()) {
            error(t, "unsigned integer constants require GLSL 1.30");
            return;
        }
        t.kind = T::kUintLit;
    }
    if (long_name(t)) return;
    if (t.kind == T::kHash || t.kind == T::kPaste) {
        error(t, "unexpected '#'");
        return;
    }
    if (t.kind == T::kOther) {
        error(t, "invalid character");
        return;
    }
    out.push(t);
}

void Pp::expand(const Token* t, size_t n, Vec<Token>& out) {
    Exp e(*this);
    e.src = t, e.n = n;
    Token x;
    while (e.next(x)) out.push(x);
}

// Integer constant expression of #if / #elif (C precedence, short-circuit aware)
struct Eval {
    Pp& pp;
    const Token* t;
    size_t n, i = 0;
    bool ok = true;

    T peek() const { return i < n ? t[i].kind : T::kEof; }
    void fail(const char* m) {
        if (ok) pp.error(i < n ? t[i] : t[n ? n - 1 : 0], m);
        ok = false;
    }
    int32_t primary(bool ev) {
        const T k = peek();
        if (k == T::kIntLit) {
            if ((t[i].flags & kTokUint) && !pp.int130()) fail("unsigned integer constants require GLSL 1.30");
            return static_cast<int32_t>(t[i++].val);
        }
        if (k == T::kLParen) {
            ++i;
            const int32_t v = cond(ev);
            if (peek() != T::kRParen) fail("expected ')' in preprocessor expression");
            else ++i;
            return v;
        }
        if (k == T::kPlus || k == T::kMinus || k == T::kTilde || k == T::kBang) {
            ++i;
            const uint32_t v = static_cast<uint32_t>(primary(ev));
            if (k == T::kMinus) return static_cast<int32_t>(0u - v);
            if (k == T::kTilde) return static_cast<int32_t>(~v);
            if (k == T::kBang) return v == 0;
            return static_cast<int32_t>(v);
        }
        if (k == T::kIdent && pp.v130() && (!ev || !pp.sh.es3)) {
            // An error by GLSL 1.30 section 3.3, zero in C and in every implementation shaders were written for
            if (ev) pp.warn(t[i], "undefined macro in preprocessor expression");
            ++i;
            return 0;
        }
        if (k == T::kIdent) {
            Str s;
            s << "undefined macro '" << pp.sh.names.str(t[i].val) << "' in preprocessor expression";
            fail(s.c_str());
        } else {
            fail(k == T::kEof ? "missing operand in preprocessor expression" : "invalid token in preprocessor expression");
        }
        i = n;
        return 0;
    }
    static int prec(T k) {
        switch (k) {
        case T::kStar: case T::kSlash: case T::kPercent: return 10;
        case T::kPlus: case T::kMinus: return 9;
        case T::kShl: case T::kShr: return 8;
        case T::kLt: case T::kGt: case T::kLe: case T::kGe: return 7;
        case T::kEqEq: case T::kNe: return 6;
        case T::kAmp: return 5;
        case T::kCaret: return 4;
        case T::kPipe: return 3;
        case T::kAndAnd: return 2;
        case T::kOrOr: return 1;
        default: return 0;
        }
    }
    int32_t binary(int min, bool ev) {
        int32_t l = primary(ev);
        for (;;) {
            const T op = peek();
            const int p = prec(op);
            if (!p || p < min || !ok) return l;
            ++i;
            const bool rev = op == T::kAndAnd ? ev && l : op == T::kOrOr ? ev && !l : ev;
            const int32_t r = binary(p + 1, rev);
            const uint32_t a = static_cast<uint32_t>(l), b = static_cast<uint32_t>(r);
            switch (op) {
            case T::kStar: l = static_cast<int32_t>(a * b); break;
            case T::kSlash:
            case T::kPercent:
                if (!r) {
                    if (ev) fail("division by zero in preprocessor expression");
                    l = 0;
                } else if (l == INT32_MIN && r == -1) {
                    l = op == T::kSlash ? l : 0;
                } else {
                    l = op == T::kSlash ? l / r : l % r;
                }
                break;
            case T::kPlus: l = static_cast<int32_t>(a + b); break;
            case T::kMinus: l = static_cast<int32_t>(a - b); break;
            case T::kShl: l = static_cast<int32_t>(a << (b & 31)); break;
            case T::kShr: l = l >> (b & 31); break;
            case T::kLt: l = l < r; break;
            case T::kGt: l = l > r; break;
            case T::kLe: l = l <= r; break;
            case T::kGe: l = l >= r; break;
            case T::kEqEq: l = l == r; break;
            case T::kNe: l = l != r; break;
            case T::kAmp: l = static_cast<int32_t>(a & b); break;
            case T::kCaret: l = static_cast<int32_t>(a ^ b); break;
            case T::kPipe: l = static_cast<int32_t>(a | b); break;
            case T::kAndAnd: l = l && r; break;
            case T::kOrOr: l = l || r; break;
            default: break;
            }
        }
    }
    int32_t cond(bool ev) {
        const int32_t c = binary(1, ev);
        if (peek() != T::kQuestion) return c;
        ++i;
        const int32_t a = cond(ev && c);
        if (peek() != T::kColon) {
            fail("expected ':' in preprocessor expression");
            return 0;
        }
        ++i;
        const int32_t b = cond(ev && !c);
        return c ? a : b;
    }
};

bool Pp::eval_expr(const Token* t, size_t n, int32_t& v) {
    Vec<Token> pre;
    for (size_t k = 0; k < n; ++k) {
        if (t[k].kind == T::kIdent && t[k].val == name("defined")) {
            size_t j = k + 1;
            const bool paren = j < n && t[j].kind == T::kLParen;
            if (paren) ++j;
            if (j >= n || t[j].kind != T::kIdent || (paren && (j + 1 >= n || t[j + 1].kind != T::kRParen))) {
                error(t[k], "invalid use of 'defined'");
                return false;
            }
            Token r = t[k];
            r.kind = T::kIntLit, r.val = find(t[j].val) ? 1 : 0;
            pre.push(r);
            k = j + (paren ? 1 : 0);
            continue;
        }
        pre.push(t[k]);
    }
    Vec<Token> ex;
    expand(pre.data(), pre.size(), ex);
    if (!ex.size()) {
        error(n ? t[0] : raw[pos ? pos - 1 : 0], "empty preprocessor expression");
        return false;
    }
    Eval e{*this, ex.data(), ex.size()};
    v = e.cond(true);
    if (e.ok && e.i != e.n) e.fail("unexpected token in preprocessor expression");
    return e.ok;
}

void Pp::do_define(const Token* t, size_t n) {
    if (!n || t[0].kind != T::kIdent) {
        error(n ? t[0] : raw[pos - 1], "expected macro name");
        return;
    }
    const char* nm = sh.names.str(t[0].val);
    if (long_name(t[0])) return;
    if (starts_with(nm, "GL_")) {
        error(t[0], "macro names beginning with 'GL_' are reserved");
        return;
    }
    if (Macro* old = find(t[0].val); old && old->predef) {
        error(t[0], "cannot redefine a predefined macro");
        return;
    }
    Macro m;
    m.name = t[0].val, m.defined = true;
    size_t k = 1;
    Vec<uint32_t> ps;
    if (k < n && t[k].kind == T::kLParen && !(t[k].flags & kTokSpace)) {
        m.func = true, ++k;
        if (k < n && t[k].kind == T::kRParen) {
            ++k;
        } else {
            for (;;) {
                if (k >= n || t[k].kind != T::kIdent) {
                    error(k < n ? t[k] : t[0], "expected macro parameter name");
                    return;
                }
                for (uint32_t p : ps)
                    if (p == t[k].val) {
                        error(t[k], "duplicate macro parameter name");
                        return;
                    }
                ps.push(t[k++].val);
                if (k < n && t[k].kind == T::kComma) {
                    ++k;
                    continue;
                }
                if (k < n && t[k].kind == T::kRParen) {
                    ++k;
                    break;
                }
                error(k < n ? t[k] : t[0], "expected ',' or ')' in macro parameter list");
                return;
            }
        }
    }
    m.nparams = static_cast<uint32_t>(ps.size());
    m.params = static_cast<uint32_t>(params.size());
    params.append(ps.data(), ps.size());
    m.body = static_cast<uint32_t>(bodies.size());
    for (; k < n; ++k) {
        Token b = t[k];
        b.flags &= static_cast<uint8_t>(~kTokBol);
        if (b.kind == T::kHash || (b.kind == T::kPaste && (!v130() || sh.es3))) {
            error(b, b.kind == T::kHash ? "the '#' operator is not supported in GLSL" : "the '##' operator requires GLSL 1.30");
            return;
        }
        if (b.kind == T::kPaste) {
            m.paste = true;
            if (bodies.size() == m.body || k + 1 == n) {
                error(b, "'##' cannot be at either end of a macro body");
                return;
            }
            if (t[k + 1].kind == T::kPaste) {
                error(b, "'##' needs a token on both sides");
                return;
            }
        }
        if (b.kind == T::kIdent)
            for (uint32_t p = 0; p < ps.size(); ++p)
                if (ps[p] == b.val) b.flags |= kTokParam, b.val = p;
        bodies.push(b);
    }
    m.nbody = static_cast<uint32_t>(bodies.size()) - m.body;
    if (Macro* old = find(t[0].val)) {
        bool same = old->func == m.func && old->nparams == m.nparams && old->nbody == m.nbody;
        for (uint32_t p = 0; same && p < m.nparams; ++p) same = params[old->params + p] == params[m.params + p];
        for (uint32_t p = 0; same && p < m.nbody; ++p) {
            const Token& a = bodies[old->body + p];
            const Token& b = bodies[m.body + p];
            same = a.kind == b.kind && a.val == b.val && (a.flags & kTokParam) == (b.flags & kTokParam);
        }
        if (!same) {
            error(t[0], "macro redefined differently");
            return;
        }
    }
    Macro* slot = add(m.name);
    if (slot) *slot = m;
}

void Pp::do_version(const Token* t, size_t n) {
    if (!n || t[0].kind != T::kIntLit) {
        error(n ? t[0] : raw[pos - 1], "expected version number after #version");
        return;
    }
    if (any_token || version_set) {
        error(t[0], "#version must occur before anything else in the shader");
        return;
    }
    const uint32_t v = t[0].val;
    if (n == 2 && (v == 300 || v == 310) && v <= sh.opt.max_es && t[1].kind == T::kIdent && str_eq(sh.names.str(t[1].val), "es")) {
        sh.es3 = static_cast<uint16_t>(v), sh.es = false, sh.version = v == 300 ? 330 : 430; // the desktop version with its features
        sh.opt.compat = false, version_set = true;
        return;
    }
    const bool profile = n == 2 && v >= 150 && t[1].kind == T::kIdent;
    const bool core = profile && str_eq(sh.names.str(t[1].val), "core"), compat = profile && str_eq(sh.names.str(t[1].val), "compatibility");
    if (compat && !ctx_compat) {
        error(t[1], "the compatibility profile is not supported");
        return;
    }
    if (n > 1 && !core && !compat) {
        error(t[1], "unexpected tokens after #version");
        return;
    }
    if (v == 100) {
        sh.es = true;
    } else if ((v == 110 || v == 120 || v == 130 || v == 140 || v == 150 || v == 330 || v == 400 || v == 410 || v == 420 || v == 430 || v == 440 || v == 450 ||
                v == 460) && v <= sh.opt.max_version && !sh.opt.es) {
        sh.es = false;
    } else {
        Str s;
        s << "unsupported GLSL version " << v;
        error(t[0], s.c_str());
        return;
    }
    sh.version = static_cast<uint16_t>(v);
    if (v >= 150) profile_compat = compat, sh.opt.compat = compat; // core is the default
    version_set = true;
}

// Extensions whose features are part of the shader's version
bool Pp::in_version(uint32_t id) const {
    struct Part {
        uint16_t version;
        uint32_t ext;
    };
    constexpr Part kPart[] = {
        {140, kExtUbo}, {140, kExtTexRect}, {140, kExtInstanced}, {150, kExtFragCoord}, {150, kExtTexMs}, {330, kExtExplicitAttribLoc},
        {330, kExtBitEnc}, {400, kExtGpuShader5}, {400, kExtTess}, {400, kExtTexGather}, {400, kExtTexLodq}, {400, kExtCubeArray}, {400, kExtSampleShading},
        {400, kExtSubroutine},
        {410, kExtSeparate}, {410, kExtViewport}, {420, kExt420Pack}, {420, kExtConsDepth}, {420, kExtPacking}, {420, kExtCounters},
        {420, kExtImages}, {430, kExtAoA}, {430, kExtUniformLoc}, {430, kExtTexLevels}, {430, kExtSsbo}, {430, kExtImageSize},
        {430, kExtCompute}, {430, kExtFragLayer}, {440, kExtEnhanced}, {450, kExtCullDist}, {450, kExtDerivControl}, {450, kExtTexSamples}, {450, kExtEs31},
    };
    constexpr Part kEs3[] = {
        {300, kExtExplicitAttribLoc}, {300, kExtUbo}, {300, kExtInstanced}, {310, kExtAoA}, {310, kExtUniformLoc}, {310, kExtSsbo}, {310, kExtCounters},
        {310, kExtImages}, {310, kExtImageSize}, {310, kExtCompute}, {310, kExtSeparate}, {310, kExtTexMs},
        {310, kExtEs31},
    };
    for (const auto& p : kEs3)
        if (p.ext == id && sh.es3 >= p.version) return true;
    for (const auto& p : kPart)
        if (p.ext == id && !sh.es && !sh.es3 && sh.version >= p.version) return true;
    return false;
}

// Extensions the context does not offer to the shader
bool Pp::unsupported(uint32_t id) const {
    const Options& o = sh.opt;
    if (id == kExtDerivatives) return !sh.es || !o.es_derivatives;
    if (sh.es || sh.es3) return true;
    switch (id) {
    case kExtInstanced: return !o.instancing;
    case kExtTexArray: return !o.texture_array;
    case kExtTexLod: return !o.texture_lod;
    case kExtTexMs: return !o.texture_ms;
    case kExtBitEnc: case kExtTexLevels: case kExtPacking: case kExt420Pack: case kExtConsDepth: case kExtAmdConsDepth: return o.max_version < 130;
    case kExtAoA: return o.max_version < 120;
    case kExtSampleShading: return !o.sample_shading;
    case kExtEnhanced: return o.max_version < 140 || !o.separate || !o.max_xfb_buffers;
    case kExtCubeArray: return !o.cube_array;
    case kExtTexGather: case kExtTexLodq: return !o.texture_gather;
    case kExtUbo: return !o.uniform_blocks;
    case kExtCompat: return !ctx_compat || o.max_version < 140;
    case kExtSeparate: return !o.separate;
    case kExtDrawParams: return !o.draw_parameters;
    case kExtViewport: case kExtFragLayer: return !o.max_viewports;
    case kExtVsLayer: return !o.vertex_layer;
    case kExtVsViewport: return !o.vertex_layer || !o.max_viewports;
    case kExtCullDist: return !o.max_cull_distances;
    case kExtSsbo: return !o.storage_buffers;
    case kExtCounters: case kExtCounterOps: return !o.atomic_counters;
    case kExtImages: case kExtImageSize: return !o.images;
    case kExtCompute: return !o.compute;
    case kExtTess: return !o.tessellation;
    case kExtGpuShader5: return !o.gpu_shader5;
    case kExtGpuShader4: return o.max_version < 130;
    case kExtSubroutine: return o.max_version < 150;
    case kExtDerivControl: return !o.derivative_control;
    case kExtTexSamples: return !o.texture_ms;
    case kExtGroupVote: return o.max_version < 130;
    case kExtEs31: return o.max_es < 310;
    case kExtPrecision: return !o.shader_precision;
    default: return false;
    }
}

void Pp::do_extension(const Token* t, size_t n) {
    if (n != 3 || t[0].kind != T::kIdent || t[1].kind != T::kColon || t[2].kind != T::kIdent) {
        error(n ? t[0] : raw[pos - 1], "invalid #extension directive");
        return;
    }
    const char* nm = sh.names.str(t[0].val);
    const char* bh = sh.names.str(t[2].val);
    const bool req = str_eq(bh, "require"), en = str_eq(bh, "enable"), warn_ = str_eq(bh, "warn"), dis = str_eq(bh, "disable");
    if (!req && !en && !warn_ && !dis) {
        error(t[2], "unknown extension behavior");
        return;
    }
    if (str_eq(nm, "all")) {
        if (req || en) error(t[2], "extension 'all' only accepts 'warn' or 'disable'");
        else
            for (uint32_t i = 0; i < kNumExt; ++i) ext[i] = (warn_ && !unsupported(i)) || in_version(i);
        return;
    }
    const uint32_t id = ext_id(nm);
    // GLSL ES takes the EXT name only (the ARB one is no ES extension)
    const bool es_instanced = (sh.es || sh.es3) && id == kExtInstanced && sh.opt.instancing && str_eq(nm, "GL_EXT_draw_instanced");
    if (id == kNone || (unsupported(id) && !es_instanced)) {
        Str s;
        s << "extension '" << nm << "' is not supported";
        if (req) error(t[0], s.c_str());
        else if (!dis) warn(t[0], s.c_str());
        return;
    }
    if (!dis || !in_version(id)) ext[id] = !dis;
    if (id == kExtCompat && sh.v150()) sh.opt.compat = !dis || profile_compat;
}

void Pp::do_line(const Token* t, size_t n) {
    Vec<Token> ex;
    expand(t, n, ex);
    if (ex.empty() || ex.size() > 2 || ex[0].kind != T::kIntLit || (ex.size() == 2 && ex[1].kind != T::kIntLit)) {
        error(n ? t[0] : raw[pos - 1], "invalid #line directive");
        return;
    }
    const Token& at = n ? t[0] : raw[pos - 1];
    line_off = static_cast<int32_t>(ex[0].val) - static_cast<int32_t>(at.line + 1);
    if (ex.size() == 2) file = static_cast<uint16_t>(ex[1].val);
}

void Pp::do_if(const Token* t, size_t n) {
    int32_t v = 0;
    if (!eval_expr(t, n, v)) v = 0;
    Cond& c = conds.back();
    c.active = v != 0 && !c.taken;
    if (c.active) c.taken = true;
}

bool parent_active(const Vec<Cond>& c) {
    for (size_t k = 0; k + 1 < c.size(); ++k)
        if (!c[k].active) return false;
    return true;
}
bool all_active(const Vec<Cond>& c) {
    for (const Cond& x : c)
        if (!x.active) return false;
    return true;
}

void Pp::directive(Vec<Token>& out) {
    ++pos;
    Vec<Token> line;
    while (pos < raw.size() && raw[pos].kind != T::kNewline) line.push(raw[pos++]);
    ++pos;
    if (line.empty()) return;
    const Token& d = line[0];
    const Token* args = line.data() + 1;
    const size_t na = line.size() - 1;
    const char* dn = d.kind == T::kIdent ? sh.names.str(d.val) : "";
    const bool active = all_active(conds);
    auto is = [&](const char* s) { return str_eq(dn, s); };
    if (is("version")) {
        if (active) do_version(args, na);
        return;
    }
    any_token = true;
    if (is("if") || is("ifdef") || is("ifndef")) {
        Cond c{false, false, false};
        conds.push(c);
        if (!active) {
            conds.back().taken = true;
            return;
        }
        if (is("if")) {
            do_if(args, na);
        } else {
            if (na != 1 || args[0].kind != T::kIdent) {
                error(d, "expected a macro name");
                return;
            }
            const bool def = find(args[0].val) != nullptr;
            conds.back().active = conds.back().taken = is("ifdef") ? def : !def;
        }
        return;
    }
    if (is("elif") || is("else") || is("endif")) {
        if (conds.empty()) {
            error(d, "unmatched conditional directive");
            return;
        }
        if (is("endif")) {
            conds.pop();
            return;
        }
        Cond& c = conds.back();
        if (c.seen_else) {
            error(d, is("else") ? "duplicate #else" : "#elif after #else");
            return;
        }
        if (!parent_active(conds)) return;
        if (is("else")) {
            c.seen_else = true;
            c.active = !c.taken;
            c.taken = true;
        } else if (c.taken) {
            c.active = false;
        } else {
            do_if(args, na);
        }
        return;
    }
    if (!active) return;
    if (is("define")) do_define(args, na);
    else if (is("undef")) {
        if (na != 1 || args[0].kind != T::kIdent) error(d, "expected a macro name");
        else if (Macro* m = find(args[0].val)) {
            if (m->predef) error(args[0], "cannot undefine a predefined macro");
            else m->defined = false;
        }
    } else if (is("error")) {
        Str s;
        s << "#error";
        if (na) {
            const uint32_t st = args[0].off;
            uint32_t en = st;
            while (en < len && src[en] != '\n' && src[en] != '\r') ++en;
            s << ' ';
            s.put(src + st, en - st);
        }
        error(d, s.c_str());
    } else if (is("pragma")) {
        // STDGL invariant(all) makes every output invariant (GLSL 1.20 section 4.6.1); other pragmas are ignored
        auto word = [&](const Token& x, const char* w) {
            return (x.kind == T::kIdent || x.kind == T::kInvariant) && str_eq(sh.names.str(x.val), w);
        };
        if (na == 5 && word(args[0], "STDGL") && word(args[1], "invariant") && args[2].kind == T::kLParen &&
            word(args[3], "all") && args[4].kind == T::kRParen) {
            if (sh.es3 && sh.stage == Stage::kFragment) error(d, "#pragma STDGL invariant(all) is not allowed in fragment shaders");
            sh.flags |= kShInvariantAll;
        }
        // GLSL 1.10 section 3.3: debug and optimize pragmas only outside function definitions; the parser checks
        if (na && (word(args[0], "debug") || word(args[0], "optimize"))) {
            Token t = d;
            t.kind = T::kPragma;
            out.push(t);
        }
    } else if (is("extension")) {
        do_extension(args, na);
    } else if (is("line")) {
        do_line(args, na);
    } else {
        error(d, "invalid preprocessor directive");
    }
}

// Lines ending in a backslash continue in the next one, also within tokens and comments
bool Pp::splice() {
    auto joined = [&](size_t k) { return src[k] == '\\' && k + 1 < len && (src[k + 1] == '\n' || src[k + 1] == '\r'); };
    size_t k = 0;
    while (k < len && !joined(k)) ++k;
    if (k == len) return true;
    for (size_t from = 0;; ++k) {
        if (k < len && !joined(k)) continue;
        spliced.append(src + from, k - from);
        if (k == len) break;
        joins.push(static_cast<uint32_t>(spliced.size()));
        ++k;
        if (src[k] == '\r' && k + 1 < len && src[k + 1] == '\n') ++k;
        from = k + 1;
    }
    src = spliced.data(), len = spliced.size();
    return !spliced.failed() && !joins.failed();
}

bool Pp::run(Vec<Token>& out) {
    // ARB_texture_rectangle is enabled by default in desktop GLSL; #extension may disable it
    if (!sh.es && ext.size() > kExtTexRect) ext[kExtTexRect] = 1;
    if (!splice()) return false;
    Lexer lx{sh, src, len};
    lx.join = joins.data(), lx.njoin = joins.size();
    if (!lx.run(raw)) return false;
    // #version can only be the first directive; find it before classifying keywords
    for (size_t k = 0; k < raw.size(); ++k) {
        if (raw[k].kind == T::kNewline) continue;
        if (raw[k].kind == T::kHash && k + 2 < raw.size() && raw[k + 1].kind == T::kIdent &&
            str_eq(sh.names.str(raw[k + 1].val), "version")) {
            pos = k;
            const Token at = raw[k];
            directive(out);
            if (!ok) return false;
            // GLSL ES 3.00 section 3.4; the shaders of many applications begin with a comment or an empty line
            bool first = true;
            for (uint32_t c = 0; c < at.off; ++c) first &= src[c] == ' ' || src[c] == '\t';
            if (sh.es3 && !first) warn(at, "#version must be in the first line of the shader");
        }
        break;
    }
    if (sh.es3) ext[kExtTexRect] = 0;
    for (uint32_t i = 0; i < kNumExt; ++i) ext[i] |= in_version(i);
    init_keywords();
    predefine("__LINE__", 0, 1);
    predefine("__FILE__", 0, 2);
    predefine("__VERSION__", sh.es3 ? sh.es3 : sh.version);
    if (sh.es3) {
        predefine("GL_ES", 1), predefine("GL_FRAGMENT_PRECISION_HIGH", 1);
        if (sh.opt.instancing) predefine("GL_EXT_draw_instanced", 1);
    } else if (sh.es) {
        predefine("GL_ES", 1);
        if (sh.stage == Stage::kFragment) predefine("GL_FRAGMENT_PRECISION_HIGH", 1);
        if (sh.opt.es_derivatives) predefine("GL_OES_standard_derivatives", 1);
        if (sh.opt.instancing) predefine("GL_EXT_draw_instanced", 1);
    } else {
        predefine("GL_ARB_texture_rectangle", 1);
        if (ctx_compat && sh.opt.max_version >= 140) predefine("GL_ARB_compatibility", 1);
        predefine("GL_ARB_draw_buffers", 1);
        if (sh.opt.instancing) predefine("GL_ARB_draw_instanced", 1), predefine("GL_EXT_draw_instanced", 1);
        if (sh.opt.texture_array) predefine("GL_EXT_texture_array", 1);
        if (sh.opt.texture_ms) predefine("GL_ARB_texture_multisample", 1);
        if (sh.opt.uniform_blocks) predefine("GL_ARB_uniform_buffer_object", 1);
        if (sh.opt.texture_lod) predefine("GL_ARB_shader_texture_lod", 1);
        if (sh.v150()) predefine(profile_compat ? "GL_compatibility_profile" : "GL_core_profile", 1);
        if (v130()) predefine("GL_FRAGMENT_PRECISION_HIGH", 1);
        predefine("GL_ARB_explicit_attrib_location", 1);
        predefine("GL_ARB_explicit_uniform_location", 1);
        predefine("GL_ARB_fragment_coord_conventions", 1);
        if (sh.opt.max_version >= 130) predefine("GL_ARB_shader_bit_encoding", 1), predefine("GL_ARB_texture_query_levels", 1),
                                         predefine("GL_ARB_shading_language_packing", 1);
        for (uint32_t i = kExtAoA; i < kNumExt; ++i)
            if (!unsupported(i)) predefine(kExtNames[i], 1);
        if (sh.opt.cube_array) predefine("GL_ARB_texture_cube_map_array", 1);
        if (!unsupported(kExtGpuShader4)) predefine("GL_EXT_gpu_shader4", 1);
        if (sh.opt.texture_gather) predefine("GL_ARB_texture_gather", 1), predefine("GL_ARB_texture_query_lod", 1);
    }
    while (pos < raw.size()) {
        const Token& t = raw[pos];
        if (t.kind == T::kNewline) {
            ++pos;
            continue;
        }
        if (t.kind == T::kHash && (t.flags & kTokBol)) {
            directive(out);
            continue;
        }
        if (!all_active(conds)) {
            while (pos < raw.size() && raw[pos].kind != T::kNewline) ++pos;
            continue;
        }
        any_token = true;
        Exp e(*this);
        e.main = true;
        Token x;
        while (e.next(x)) {
            if (x.kind == T::kNewline) break;
            emit(x, out);
        }
        if (!ok) break;
    }
    if (!conds.empty()) {
        Token last = raw.back();
        error(last, "unterminated #if/#ifdef/#ifndef");
    }
    if (unsigned_pending) error(unsigned_at, "'unsigned' must be followed by 'int'");
    Token eof = raw.back();
    eof.kind = T::kEof;
    eof.line = lline(eof), eof.file = file;
    out.push(eof);
    return ok && !out.failed() && !sh.names.pool.failed();
}

} // namespace

uint32_t ext_id(const char* name) {
    for (uint32_t i = 0; i < kNumExt; ++i)
        if (str_eq(name, kExtNames[i])) return i;
    // other names of the same shading language extension
    if (str_eq(name, "GL_EXT_draw_instanced")) return kExtInstanced;
    return kNone;
}

bool preprocess(Shader& sh, const char* src, size_t len, Vec<Token>& out, Vec<uint32_t>& extensions) {
    extensions.resize(kNumExt);
    Pp pp(sh, src, len, extensions);
    return pp.run(out);
}

bool tokenize_plain(Shader& sh, const char* src, size_t len, Vec<Token>& out) {
    Vec<uint32_t> ext;
    if (!ext.resize(kNumExt)) return false;
    ext[kExtTess] = sh.stage == Stage::kTessCtrl || sh.stage == Stage::kTessEval; // 'patch'
    Pp pp(sh, src, len, ext);
    Lexer lx{sh, src, len};
    if (!lx.run(pp.raw)) return false;
    pp.init_keywords();
    for (const Token& t : pp.raw)
        if (t.kind != T::kNewline) pp.emit(t, out);
    Token eof;
    eof.kind = T::kEof;
    out.push(eof);
    return pp.ok;
}

} // namespace gpu::shader::glsl
