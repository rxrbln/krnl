// GL_ARB_vertex_program / GL_ARB_fragment_program assembly front end producing shader IR
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/arb.h"

namespace gpu::shader::arb {
namespace {

bool is_digit(char c) { return c >= '0' && c <= '9'; }
bool is_alpha(char c) { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_' || c == '$'; }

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

enum class T : uint8_t { kEnd, kIdent, kNum, kPunct };

struct Token {
    T t = T::kEnd;
    uint32_t pos = 0, len = 0;
    float num = 0.0f;
    bool integer = false;
    char ch = 0; // kPunct: the character, '.' + '.' range is 'r'
};

enum class SymKind : uint8_t { kTemp, kAddress, kAttrib, kParam, kOutput, kAlias };

struct Sym {
    uint32_t pos, len; // name in the source
    SymKind kind;
    uint32_t reg;       // temp, input / attribute temp, first constant slot, output
    uint32_t count = 1; // parameter array size
    bool array = false;
    bool out_temp = false; // kOutput written through a temp copied at the end
    File file = File::kNone; // kAttrib: kInput or kTemp
};

// Result written through a temporary that END copies to the output (depth z -> x, fogged colours)
struct OutCopy {
    uint32_t temp, out;
    uint8_t src_comp; // 0xff: whole register
    bool fog;
};

// Attribute registers bound to an input, keyed by binding
struct AttribBind {
    Sem sem;
    uint8_t index;
    uint32_t loc; // vertex attribute location, ~0 for fragment attributes
    File file;
    uint32_t reg;
};

constexpr uint8_t kSwzX = swz_rep(0);

struct Parser {
    Stage stage;
    const char* s;
    size_t n;
    const Limits& lim;
    Program& out;
    Module& m;
    size_t i = 0;
    Token tok;
    bool failed = false;
    bool seen_statement = false, uses_kill = false, writes_depth = false;
    uint8_t precision = 0; // 1 fastest, 2 nicest
    Vec<Sym> syms;
    Vec<AttribBind> attribs;
    Vec<OutCopy> copies;
    bool shadow = false;     // OPTION ARB_fragment_program_shadow
    Vec<uint8_t> tex_target; // per unit: target + 1, 0 unused
    uint32_t scratch[4] = {};
    Vec<uint8_t> written;           // temps written since the last indirection start

    Parser(Stage st, const char* src, size_t len, const Limits& l, Program& o)
        : stage(st), s(src), n(len), lim(l), out(o), m(o.m) {}

    bool vp() const { return stage == Stage::kVertex; }

    // --- Errors ---
    bool error(uint32_t pos, const char* msg) {
        if (failed) return false;
        failed = true;
        uint32_t line = 1, col = 1;
        for (uint32_t k = 0; k < pos && k < n; ++k) {
            if (s[k] == '\n') ++line, col = 1;
            else ++col;
        }
        out.err_pos = pos;
        out.err.clear();
        auto put = [&](const char* t) { while (*t) out.err.push(*t++); };
        auto putu = [&](uint32_t v) {
            char b[12];
            int k = 0;
            do b[k++] = static_cast<char>('0' + v % 10u), v /= 10u; while (v);
            while (k) out.err.push(b[--k]);
        };
        put("line "), putu(line), put(", column "), putu(col), put(": "), put(msg);
        out.err.push('\0');
        return false;
    }
    bool error(const char* msg) { return error(tok.pos, msg); }

    // --- Lexer ---
    void skip_space() {
        while (i < n) {
            if (s[i] == '#') {
                while (i < n && s[i] != '\n') ++i;
            } else if (s[i] == ' ' || s[i] == '\t' || s[i] == '\n' || s[i] == '\r' || s[i] == '\f' || s[i] == '\v') {
                ++i;
            } else {
                break;
            }
        }
    }

    void next() {
        skip_space();
        tok = Token{};
        tok.pos = static_cast<uint32_t>(i);
        if (i >= n) return;
        const char c = s[i];
        // Texture targets 1D, 2D, 3D are identifiers
        if (c >= '1' && c <= '3' && i + 1 < n && s[i + 1] == 'D' && (i + 2 >= n || !(is_alpha(s[i + 2]) || is_digit(s[i + 2])))) {
            tok.t = T::kIdent, tok.len = 2, i += 2;
            return;
        }
        if (is_alpha(c)) {
            size_t k = i;
            while (k < n && (is_alpha(s[k]) || is_digit(s[k]))) ++k;
            tok.t = T::kIdent, tok.len = static_cast<uint32_t>(k - i), i = k;
            return;
        }
        if (is_digit(c) || (c == '.' && i + 1 < n && is_digit(s[i + 1]))) {
            double mant = 0.0;
            int32_t exp = 0, sig = 0;
            bool integer = true;
            auto digit = [&](char ch, bool frac) {
                if (sig < 18) {
                    mant = mant * 10.0 + (ch - '0');
                    if (mant > 0.0) ++sig;
                    if (frac) --exp;
                } else if (!frac) {
                    ++exp;
                }
            };
            while (i < n && is_digit(s[i])) digit(s[i++], false);
            // A '.' belongs to the number unless it starts a range or a swizzle suffix
            if (i < n && s[i] == '.' && !(i + 1 < n && (s[i + 1] == '.' || (is_alpha(s[i + 1]) && s[i + 1] != 'e' && s[i + 1] != 'E')))) {
                ++i, integer = false;
                while (i < n && is_digit(s[i])) digit(s[i++], true);
            }
            if (i < n && (s[i] == 'e' || s[i] == 'E')) {
                size_t k = i + 1;
                bool neg = false;
                if (k < n && (s[k] == '+' || s[k] == '-')) neg = s[k] == '-', ++k;
                if (k < n && is_digit(s[k])) {
                    int32_t e = 0;
                    while (k < n && is_digit(s[k])) {
                        if (e < 100000) e = e * 10 + (s[k] - '0');
                        ++k;
                    }
                    exp += neg ? -e : e, i = k, integer = false;
                }
            }
            tok.t = T::kNum, tok.num = make_float(mant, exp), tok.integer = integer;
            tok.len = static_cast<uint32_t>(i - tok.pos);
            return;
        }
        tok.t = T::kPunct, tok.ch = c, ++i;
        if (c == '.' && i < n && s[i] == '.') tok.ch = 'r', ++i;
        tok.len = static_cast<uint32_t>(i - tok.pos);
    }

    bool is(const char* w) const {
        if (tok.t != T::kIdent) return false;
        uint32_t k = 0;
        for (; k < tok.len; ++k)
            if (w[k] != s[tok.pos + k]) return false;
        return w[k] == '\0';
    }
    bool punct(char c) const { return tok.t == T::kPunct && tok.ch == c; }
    bool accept(char c) {
        if (!punct(c)) return false;
        next();
        return true;
    }
    bool expect(char c) {
        if (accept(c)) return true;
        char msg[] = "expected 'x'";
        msg[10] = c == 'r' ? '.' : c;
        return error(msg);
    }
    bool accept_word(const char* w) {
        if (!is(w)) return false;
        next();
        return true;
    }
    // ".word" for one of the given words, else nothing consumed (a following '.' may start a mask or swizzle)
    int member(const char* const* words, int n) {
        if (!punct('.')) return -1;
        const size_t si = i;
        const Token st = tok;
        next();
        for (int k = 0; k < n; ++k)
            if (is(words[k])) return next(), k;
        i = si, tok = st;
        return -1;
    }
    bool expect_word(const char* w) {
        if (accept_word(w)) return true;
        return error("unexpected token");
    }
    // Non-negative integer
    bool integer(uint32_t& v) {
        if (tok.t != T::kNum || !tok.integer || tok.num > 1e9f) return error("expected an integer");
        v = static_cast<uint32_t>(tok.num);
        next();
        return true;
    }
    // [n]
    bool index(uint32_t& v, uint32_t limit) {
        const uint32_t at = tok.pos;
        if (!expect('[') || !integer(v) || !expect(']')) return false;
        return v < limit || error(at, "index out of range");
    }
    // Optional [n], default 0
    bool opt_index(uint32_t& v, uint32_t limit) {
        v = 0;
        return !punct('[') || index(v, limit);
    }

    // --- Symbols ---
    Sym* find(uint32_t pos, uint32_t len) {
        for (Sym& y : syms)
            if (y.len == len && __builtin_memcmp(s + y.pos, s + pos, len) == 0) {
                if (y.kind == SymKind::kAlias) return &syms[y.reg];
                return &y;
            }
        return nullptr;
    }
    // Reserved words of the program type (ARB_vertex_program section 2.14.2, ARB_fragment_program 3.11.2);
    // fragment instructions that saturate are reserved with _SAT as well
    bool reserved(uint32_t pos, uint32_t len) const {
        static const char* const kInst[] = {
            "ABS", "ADD", "DP3", "DP4", "DPH", "DST", "EX2", "FLR", "FRC", "LG2", "LIT", "MAD", "MAX", "MIN", "MOV",
            "MUL", "POW", "RCP", "RSQ", "SGE", "SLT", "SUB", "SWZ", "XPD"};
        static const char* const kVp[] = {"ARL", "EXP", "LOG", "ADDRESS", "vertex"};
        static const char* const kFpInst[] = {"CMP", "COS", "LRP", "SCS", "SIN", "TEX", "TXB", "TXP"};
        static const char* const kFp[] = {"KIL", "fragment", "texture"};
        static const char* const kWords[] = {"ALIAS", "ATTRIB", "END", "OPTION", "OUTPUT", "PARAM", "TEMP",
                                             "program", "result", "state"};
        auto in = [&](const char* const* ws, size_t count, uint32_t n) {
            for (size_t i = 0; i < count; ++i) {
                uint32_t k = 0;
                while (k < n && ws[i][k] == s[pos + k]) ++k;
                if (k == n && ws[i][k] == '\0') return true;
            }
            return false;
        };
        constexpr size_t kI = sizeof(kInst) / sizeof(*kInst), kW = sizeof(kWords) / sizeof(*kWords);
        if (in(kInst, kI, len) || in(kWords, kW, len)) return true;
        if (vp()) return in(kVp, sizeof(kVp) / sizeof(*kVp), len);
        if (in(kFpInst, sizeof(kFpInst) / sizeof(*kFpInst), len) || in(kFp, sizeof(kFp) / sizeof(*kFp), len)) return true;
        const bool sat = len > 4 && __builtin_memcmp(s + pos + len - 4, "_SAT", 4) == 0;
        return sat && (in(kInst, kI, len - 4) || in(kFpInst, sizeof(kFpInst) / sizeof(*kFpInst), len - 4));
    }
    bool declare(SymKind kind, uint32_t reg, Sym*& y) {
        if (tok.t != T::kIdent) return error("expected an identifier");
        if (reserved(tok.pos, tok.len)) return error("reserved word used as a name");
        if (find(tok.pos, tok.len)) return error("duplicate declaration");
        Sym v{tok.pos, tok.len, kind, reg};
        if (!syms.push(v)) return error("out of memory");
        y = &syms.back();
        next();
        return true;
    }

    // --- Parameters ---
    uint32_t add_param(const Param& p) {
        out.params.push(p);
        return static_cast<uint32_t>(out.params.size() - 1);
    }
    // Inline parameters with the same source share a slot
    uint32_t inline_param(const Param& p) {
        for (uint32_t k = 0; k < out.params.size(); ++k) {
            const Param& q = out.params[k];
            if (q.kind != p.kind) continue;
            if (p.kind == ParamKind::kConst ? __builtin_memcmp(q.v, p.v, sizeof(p.v)) == 0
                : p.kind == ParamKind::kState ? q.state == p.state : q.index == p.index) {
                return k;
            }
        }
        return add_param(p);
    }

    // Signed number
    bool signed_num(float& v) {
        bool neg = false;
        if (accept('-')) neg = true;
        else accept('+');
        if (tok.t != T::kNum) return error("expected a number");
        v = neg ? -tok.num : tok.num;
        next();
        return true;
    }
    // {a[, b[, c[, d]]]} with missing components (0, 0, 1)
    bool const_vector(Param& p) {
        p.kind = ParamKind::kConst;
        p.v[0] = p.v[1] = p.v[2] = 0.0f, p.v[3] = 1.0f;
        if (!expect('{')) return false;
        for (uint32_t c = 0; c < 4; ++c) {
            if (!signed_num(p.v[c])) return false;
            if (!accept(',')) break;
            if (c == 3) return error("too many components");
        }
        return expect('}');
    }

    // state.matrix.<name>[.<modifier>][.row[a[..b]]]; rows = number of items produced
    bool matrix_binding(Vec<Param>& items, bool multi) {
        State st;
        st.kind = StateKind::kMatrix;
        uint32_t idx = 0;
        if (accept_word("modelview")) {
            st.a = kMatModelView;
            if (punct('[') && !index(idx, 1)) return false;
        } else if (accept_word("projection")) {
            st.a = kMatProjection;
        } else if (accept_word("mvp")) {
            st.a = kMatMvp;
        } else if (accept_word("texture")) {
            st.a = kMatTexture;
            if (!opt_index(idx, lim.tex_coords)) return false;
        } else if (accept_word("program")) {
            st.a = kMatProgram;
            if (!index(idx, lim.program_matrices)) return false;
        } else if (is("palette")) {
            return error("matrix palettes are not supported");
        } else {
            return error("unknown matrix");
        }
        st.index = static_cast<uint16_t>(idx);
        uint32_t first = 0, last = 3;
        bool row = false;
        // At most one of inverse, transpose and invtrans, then optionally the rows
        static const char* const kMod[] = {"inverse", "transpose", "invtrans", "row"};
        int k = member(kMod, 4);
        if (k >= 0 && k < 3) st.b = static_cast<uint8_t>(k + 1), k = member(kMod + 3, 1) >= 0 ? 3 : -1;
        if (k == 3) {
            row = true;
            const uint32_t at = tok.pos;
            if (!expect('[') || !integer(first)) return false;
            last = first;
            if (accept('r') && !integer(last)) return false;
            if (!expect(']')) return false;
            if (first > 3 || last > 3 || last < first) return error(at, "invalid matrix row");
        }
        if (!multi && (!row || first != last)) return error("a single matrix row is required");
        for (uint32_t r = first; r <= last; ++r) {
            Param p;
            p.kind = ParamKind::kState, p.state = st, p.state.c = static_cast<uint8_t>(r);
            items.push(p);
        }
        return true;
    }

    bool face(uint8_t& f) {
        if (accept_word("front")) f = 0;
        else if (accept_word("back")) f = 1;
        else return error("expected front or back");
        return true;
    }

    // state.* binding after "state"; multi allows whole matrices
    bool state_binding(Vec<Param>& items, bool multi) {
        if (!expect('.')) return false;
        Param p;
        p.kind = ParamKind::kState;
        State& st = p.state;
        uint32_t idx = 0;
        auto member = [&](const char* const* names, uint32_t count, uint8_t& field) {
            for (uint32_t k = 0; k < count; ++k)
                if (accept_word(names[k])) return field = static_cast<uint8_t>(k), true;
            return error("unknown state member");
        };
        static const char* const kMat[] = {"ambient", "diffuse", "specular", "emission", "shininess"};
        if (accept_word("matrix")) {
            return expect('.') && matrix_binding(items, multi);
        } else if (accept_word("material")) {
            st.kind = StateKind::kMaterial;
            if (!expect('.')) return false;
            if (is("front") || is("back")) {
                if (!face(st.a) || !expect('.')) return false;
            }
            if (!member(kMat, 5, st.b)) return false;
        } else if (accept_word("light")) {
            st.kind = StateKind::kLight;
            if (!index(idx, lim.lights) || !expect('.')) return false;
            static const char* const kL[] = {"ambient", "diffuse", "specular", "position", "attenuation", "spot", "half"};
            if (!member(kL, 7, st.b)) return false;
            if (st.b == 5 && (!expect('.') || !expect_word("direction"))) return false;
        } else if (accept_word("lightmodel")) {
            if (!expect('.')) return false;
            if (accept_word("ambient")) {
                st.kind = StateKind::kLightModelAmbient;
            } else {
                st.kind = StateKind::kLightModelScene;
                if (is("front") || is("back")) {
                    if (!face(st.a) || !expect('.')) return false;
                }
                if (!expect_word("scenecolor")) return false;
            }
        } else if (accept_word("lightprod")) {
            st.kind = StateKind::kLightProd;
            if (!index(idx, lim.lights) || !expect('.')) return false;
            if (is("front") || is("back")) {
                if (!face(st.a) || !expect('.')) return false;
            }
            if (!member(kMat, 3, st.b)) return false;
        } else if (accept_word("texgen")) {
            st.kind = StateKind::kTexGen;
            if (!opt_index(idx, lim.tex_coords) || !expect('.')) return false;
            static const char* const kPlane[] = {"eye", "object"};
            static const char* const kCoord[] = {"s", "t", "r", "q"};
            if (!member(kPlane, 2, st.a) || !expect('.') || !member(kCoord, 4, st.b)) return false;
        } else if (accept_word("fog")) {
            if (!expect('.')) return false;
            if (accept_word("color")) st.kind = StateKind::kFogColor;
            else if (accept_word("params")) st.kind = StateKind::kFogParams;
            else return error("unknown fog member");
        } else if (accept_word("clip")) {
            st.kind = StateKind::kClipPlane;
            if (!index(idx, lim.clip_planes) || !expect('.') || !expect_word("plane")) return false;
        } else if (accept_word("point")) {
            if (!expect('.')) return false;
            if (accept_word("size")) st.kind = StateKind::kPointSize;
            else if (accept_word("attenuation")) st.kind = StateKind::kPointAtten;
            else return error("unknown point member");
        } else if (accept_word("texenv")) {
            st.kind = StateKind::kTexEnvColor;
            if (!opt_index(idx, lim.tex_units) || !expect('.') || !expect_word("color")) return false;
        } else if (accept_word("depth")) {
            st.kind = StateKind::kDepthRange;
            if (!expect('.') || !expect_word("range")) return false;
        } else {
            return error("unknown state");
        }
        st.index = static_cast<uint16_t>(idx);
        items.push(p);
        return true;
    }

    // program.env[a] / program.local[a], or [a..b] when multi
    bool program_binding(Vec<Param>& items, bool multi) {
        Param p;
        if (!expect('.')) return false;
        uint32_t limit;
        if (accept_word("env")) p.kind = ParamKind::kEnv, limit = lim.env;
        else if (accept_word("local")) p.kind = ParamKind::kLocal, limit = lim.local;
        else return error("expected env or local");
        const uint32_t at = tok.pos;
        uint32_t a = 0, b = 0;
        if (!expect('[') || !integer(a)) return false;
        b = a;
        if (multi && accept('r') && !integer(b)) return false;
        if (!expect(']')) return false;
        if (a >= limit || b >= limit || b < a) return error(at, "parameter index out of range");
        for (uint32_t k = a; k <= b; ++k) {
            p.index = k;
            items.push(p);
        }
        return true;
    }

    // One parameter item: constant, state or program binding
    bool param_item(Vec<Param>& items, bool multi) {
        if (accept_word("state")) return state_binding(items, multi);
        if (accept_word("program")) return program_binding(items, multi);
        Param p;
        if (punct('{')) {
            if (!const_vector(p)) return false;
        } else {
            float v;
            if (!signed_num(v)) return false;
            p.kind = ParamKind::kConst;
            p.v[0] = p.v[1] = p.v[2] = p.v[3] = v;
        }
        items.push(p);
        return true;
    }

    bool decl_param() {
        Sym* y;
        if (!declare(SymKind::kParam, static_cast<uint32_t>(out.params.size()), y)) return false;
        const uint32_t sym = static_cast<uint32_t>(y - syms.data());
        Vec<Param> items;
        bool array = false;
        uint32_t size = 0;
        const uint32_t at = tok.pos;
        if (accept('[')) {
            array = true;
            const bool sized = !punct(']');
            if (sized && !integer(size)) return false;
            if (!expect(']')) return false;
            if (punct('[') || (sized && size == 0)) return error(at, "invalid array size");
        }
        if (!expect('=')) return false;
        if (array) {
            if (!expect('{')) return false;
            do {
                if (!param_item(items, true)) return false;
            } while (accept(','));
            if (!expect('}')) return false;
            if (size && items.size() != size) return error(at, "array size does not match its initializer");
        } else {
            if (!param_item(items, false)) return false;
            if (items.size() != 1) return error(at, "single parameter bound to several values");
        }
        syms[sym].reg = static_cast<uint32_t>(out.params.size());
        syms[sym].count = static_cast<uint32_t>(items.size());
        syms[sym].array = array;
        for (const Param& p : items) add_param(p);
        return true;
    }

    // --- Attributes ---
    bool attrib_binding(uint32_t at, File& file, uint32_t& reg) {
        Sem sem = Sem::kGeneric;
        uint32_t idx = 0, loc = ~0u;
        bool generic = false;
        if (vp()) {
            if (!expect_word("vertex") || !expect('.')) return false;
            if (accept_word("position")) {
                loc = 0;
            } else if (accept_word("normal")) {
                loc = 2;
            } else if (accept_word("color")) {
                static const char* const kSel[] = {"primary", "secondary"};
                loc = member(kSel, 2) == 1 ? 4 : 3;
            } else if (accept_word("fogcoord")) {
                loc = 5;
            } else if (accept_word("texcoord")) {
                if (!opt_index(idx, lim.tex_coords)) return false;
                loc = 8 + idx;
            } else if (accept_word("attrib")) {
                if (!index(idx, lim.attribs)) return false;
                loc = idx, generic = true;
            } else if (is("weight") || is("matrixindex")) {
                return error("vertex blending is not supported");
            } else {
                return error("unknown vertex attribute");
            }
            if (loc >= 32 || loc >= lim.attribs) return error(at, "attribute location out of range");
            const uint32_t bit = 1u << loc;
            if ((generic ? out.attr_conv : out.attr_generic) & bit)
                return error(at, "generic attribute aliases a conventional attribute in use");
            (generic ? out.attr_generic : out.attr_conv) |= bit;
            idx = loc;
        } else {
            if (!expect_word("fragment") || !expect('.')) return false;
            if (accept_word("color")) {
                static const char* const kSel[] = {"primary", "secondary"};
                sem = Sem::kColor;
                idx = member(kSel, 2) == 1 ? 1 : 0;
            } else if (accept_word("texcoord")) {
                sem = Sem::kTexCoord;
                if (!opt_index(idx, lim.tex_coords)) return false;
            } else if (accept_word("fogcoord")) {
                sem = Sem::kFog;
            } else if (accept_word("position")) {
                sem = Sem::kFragCoord;
            } else {
                return error("unknown fragment attribute");
            }
        }
        for (const AttribBind& a : attribs)
            if (a.sem == sem && a.index == idx) return file = a.file, reg = a.reg, true;
        const uint32_t in = m.input(sem, static_cast<uint8_t>(idx));
        file = File::kInput, reg = in;
        // fragment.fogcoord is (f, 0, 0, 1)
        if (!vp() && sem == Sem::kFog) {
            m.inputs[in].mask = 1;
            file = File::kTemp, reg = m.temp();
            m.emit(Op::kMov, rdst(reg, 1), isrc(in, kSwzX));
            m.emit(Op::kMov, rdst(reg, 0xe), msrc(m.imm_f(0.0f, 0.0f, 0.0f, 1.0f)));
        }
        if (sem == Sem::kFragCoord && out.pixel_center_integer) {
            file = File::kTemp, reg = m.temp();
            m.emit(Op::kAdd, rdst(reg), isrc(in), msrc(m.imm_f(-0.5f, -0.5f, 0.0f, 0.0f)));
        }
        attribs.push(AttribBind{sem, static_cast<uint8_t>(idx), loc, file, reg});
        ++out.use.attribs;
        if (out.use.attribs > lim.attribs) return error(at, "too many attributes");
        return true;
    }

    // --- Results ---
    bool result_binding(uint32_t at, uint32_t& reg, bool& via_temp) {
        if (!expect_word("result") || !expect('.')) return false;
        Sem sem;
        uint32_t idx = 0;
        via_temp = false;
        uint8_t copy_comp = 0xff;
        bool fog = false;
        if (vp()) {
            if (accept_word("position")) {
                if (out.position_invariant) return error(at, "position-invariant programs cannot write result.position");
                sem = Sem::kPosition;
            } else if (accept_word("color")) {
                static const char* const kFace[] = {"front", "back", "primary", "secondary"};
                static const char* const kSel[] = {"primary", "secondary"};
                sem = Sem::kColor;
                const int f = member(kFace, 4);
                if (f == 1) sem = Sem::kBackColor;
                if (f == 3 || (f < 2 && f >= 0 && member(kSel, 2) == 1)) idx = 1;
            } else if (accept_word("fogcoord")) {
                sem = Sem::kFog;
            } else if (accept_word("pointsize")) {
                sem = Sem::kPointSize;
            } else if (accept_word("texcoord")) {
                sem = Sem::kTexCoord;
                if (!opt_index(idx, lim.tex_coords)) return false;
            } else {
                return error("unknown result");
            }
        } else {
            if (accept_word("color")) {
                sem = Sem::kColor;
                if (punct('[')) {
                    if (!out.draw_buffers) return error("result.color[n] requires OPTION ARB_draw_buffers");
                    if (!index(idx, lim.draw_buffers)) return false;
                }
                fog = out.fog != Fog::kNone;
                via_temp = fog;
            } else if (accept_word("depth")) {
                sem = Sem::kDepth, via_temp = true, copy_comp = 2, writes_depth = true;
            } else {
                return error("unknown result");
            }
        }
        const uint8_t mask = sem == Sem::kFog || sem == Sem::kPointSize || sem == Sem::kDepth ? 1 : kMaskAll;
        const uint32_t o = m.output(sem, static_cast<uint8_t>(idx), mask);
        if (!via_temp) return reg = o, true;
        for (const OutCopy& c : copies)
            if (c.out == o) return reg = c.temp, true;
        reg = m.temp();
        copies.push(OutCopy{reg, o, copy_comp, fog});
        return true;
    }

    // --- Operands ---
    bool swizzle_letter(char c, uint8_t& comp, int& set) {
        const char* const xyzw = "xyzw";
        const char* const rgba = "rgba";
        for (uint8_t k = 0; k < 4; ++k) {
            if (c == xyzw[k] && set != 2) return comp = k, set = 1, true;
            if (c == rgba[k] && !vp() && set != 1) return comp = k, set = 2, true;
        }
        return false;
    }
    // .x / .xyzw suffix; scalar requires a single component
    bool swizzle_suffix(uint8_t& sw, bool scalar) {
        sw = kSwzId;
        if (!punct('.')) {
            if (scalar) return error("scalar operand requires a component selector");
            return true;
        }
        next();
        if (tok.t != T::kIdent || (tok.len != 1 && tok.len != 4) || (scalar && tok.len != 1))
            return error("invalid swizzle");
        uint8_t c[4];
        int set = 0;
        for (uint32_t k = 0; k < tok.len; ++k)
            if (!swizzle_letter(s[tok.pos + k], c[k], set)) return error("invalid swizzle");
        sw = tok.len == 1 ? swz_rep(c[0]) : swz(c[0], c[1], c[2], c[3]);
        next();
        return true;
    }

    // Address register component use: A.x
    bool address_comp() {
        if (!expect('.')) return false;
        if (!is("x")) return error("address registers have only an x component");
        next();
        return true;
    }

    // Source register without swizzle
    bool src_reg(Src& r) {
        r = Src{};
        const uint32_t at = tok.pos;
        if (is("vertex") || is("fragment")) {
            File f;
            uint32_t reg;
            if ((vp() ? !is("vertex") : !is("fragment"))) return error("attribute of the other program type");
            if (!attrib_binding(at, f, reg)) return false;
            r.file = f, r.index = reg;
            return true;
        }
        if (is("state") || is("program") || punct('{') || tok.t == T::kNum) {
            Vec<Param> items;
            if (!param_item(items, false)) return false;
            r.file = File::kConst, r.index = inline_param(items[0]);
            return true;
        }
        if (is("result")) return error("results cannot be read");
        if (tok.t != T::kIdent) return error("expected a source register");
        Sym* y = find(tok.pos, tok.len);
        if (!y) return error("undefined identifier");
        next();
        switch (y->kind) {
        case SymKind::kTemp: r.file = File::kTemp, r.index = y->reg; return true;
        case SymKind::kAttrib: r.file = y->file, r.index = y->reg; return true;
        case SymKind::kParam:
            r.file = File::kConst, r.index = y->reg;
            if (!y->array) return true;
            if (!expect('[')) return false;
            if (tok.t == T::kNum) {
                uint32_t k;
                const uint32_t ia = tok.pos;
                if (!integer(k)) return false;
                if (k >= y->count) return error(ia, "array index out of range");
                r.index += k;
            } else {
                if (!vp()) return error("relative addressing requires a vertex program");
                // Each element of a relatively addressed array must bind distinct state or program parameters
                for (uint32_t i = 0; i < y->count; ++i) {
                    const Param& pi = out.params[y->reg + i];
                    if (pi.kind == ParamKind::kConst) continue;
                    for (uint32_t j = i + 1; j < y->count; ++j) {
                        const Param& pj = out.params[y->reg + j];
                        if (pj.kind == pi.kind && pj.index == pi.index && (pi.kind != ParamKind::kState || pj.state == pi.state))
                            return error("parameter multiply bound in a relatively addressed array");
                    }
                }
                if (tok.t != T::kIdent) return error("expected an index");
                Sym* a = find(tok.pos, tok.len);
                if (!a || a->kind != SymKind::kAddress) return error("expected an address register");
                next();
                if (!address_comp()) return false;
                int32_t off = 0;
                if (punct('+') || punct('-')) {
                    const bool neg = punct('-');
                    next();
                    uint32_t k;
                    const uint32_t ia = tok.pos;
                    if (!integer(k)) return false;
                    if (k >= lim.params) return error(ia, "relative offset out of range");
                    off = neg ? -static_cast<int32_t>(k) : static_cast<int32_t>(k);
                }
                const int32_t base = static_cast<int32_t>(r.index) + off;
                if (base >= 0) {
                    r.index = static_cast<uint32_t>(base), r.rel = a->reg;
                } else {
                    // Negative static part: add it to the address in a scratch register
                    m.emit(Op::kIAdd, rdst(scratch[3], 1), rsrc(a->reg, kSwzX),
                           msrc(m.imm_u(static_cast<uint32_t>(base), 0, 0, 0)));
                    r.index = 0, r.rel = scratch[3];
                }
            }
            return expect(']');
        case SymKind::kAddress: return error(at, "address registers can only be used as array indices");
        case SymKind::kOutput: return error(at, "results cannot be read");
        default: return error(at, "invalid source register");
        }
    }

    // [-]reg[.swizzle]
    bool src(Src& r, bool scalar) {
        bool neg = false;
        if (accept('-')) neg = true;
        else accept('+');
        if (!src_reg(r)) return false;
        uint8_t sw;
        if (!swizzle_suffix(sw, scalar)) return false;
        r.swizzle = sw, r.neg = neg;
        return true;
    }

    // Destination: temp, output or result binding with optional mask
    bool dst(Dst& d) {
        d = Dst{};
        const uint32_t at = tok.pos;
        if (is("result")) {
            uint32_t reg;
            bool via_temp;
            if (!result_binding(at, reg, via_temp)) return false;
            d.file = via_temp ? File::kTemp : File::kOutput, d.index = reg;
        } else {
            if (tok.t != T::kIdent) return error("expected a destination register");
            Sym* y = find(tok.pos, tok.len);
            if (!y) return error("undefined identifier");
            next();
            if (y->kind == SymKind::kTemp) d.file = File::kTemp, d.index = y->reg;
            else if (y->kind == SymKind::kOutput) d.file = y->out_temp ? File::kTemp : File::kOutput, d.index = y->reg;
            else return error(at, "destination is not writable");
        }
        if (d.file == File::kTemp) note_write(d.index);
        if (!punct('.')) return true;
        next();
        if (tok.t != T::kIdent || tok.len > 4) return error("invalid write mask");
        uint8_t mask = 0;
        int set = 0, last = -1;
        for (uint32_t k = 0; k < tok.len; ++k) {
            uint8_t c;
            if (!swizzle_letter(s[tok.pos + k], c, set) || static_cast<int>(c) <= last) return error("invalid write mask");
            last = c, mask |= static_cast<uint8_t>(1u << c);
        }
        d.mask = mask;
        next();
        return true;
    }

    void note_write(uint32_t t) {
        if (t >= written.size()) written.resize(t + 1);
        if (t < written.size()) written[t] = 1;
    }
    bool written_temp(const Src& r) const { return r.file == File::kTemp && r.index < written.size() && written[r.index]; }

    // --- Instructions ---
    Dst final_dst(Dst d, bool sat) {
        d.sat = sat;
        return d;
    }

    // Copies a scratch result to the destination
    void store(const Dst& d, uint32_t t) { m.emit(Op::kMov, d, rsrc(t)); }

    // 1.0 / 0.0 from an IR comparison
    void set_on(Op cmp, const Dst& d, const Src& a, const Src& b) {
        Dst t = rdst(scratch[0], d.mask);
        m.emit(cmp, t, a, b);
        Dst o = d;
        o.sat = false;
        m.emit(Op::kAnd, o, rsrc(scratch[0]), msrc(m.imm_u(0x3f800000u, 0x3f800000u, 0x3f800000u, 0x3f800000u)));
    }

    bool instruction() {
        const uint32_t at = tok.pos;
        char name[8] = {};
        uint32_t len = tok.len;
        bool sat = false;
        if (len > 4 && s[tok.pos + len - 4] == '_' && s[tok.pos + len - 3] == 'S' && s[tok.pos + len - 2] == 'A' &&
            s[tok.pos + len - 1] == 'T') {
            if (vp()) return error("saturation requires a fragment program");
            sat = true, len -= 4;
        }
        if (len != 3) return error("unknown instruction");
        for (uint32_t k = 0; k < 3; ++k) name[k] = s[tok.pos + k];
        auto op_is = [&](const char* w) { return name[0] == w[0] && name[1] == w[1] && name[2] == w[2]; };
        struct Def { const char* name; uint8_t srcs; bool scalar, vp, fp; };
        static const Def kDefs[] = {
            {"ABS", 1, false, true, true}, {"ADD", 2, false, true, true}, {"ARL", 1, true, true, false},
            {"CMP", 3, false, false, true}, {"COS", 1, true, false, true}, {"DP3", 2, false, true, true},
            {"DP4", 2, false, true, true}, {"DPH", 2, false, true, true}, {"DST", 2, false, true, true},
            {"EX2", 1, true, true, true}, {"EXP", 1, true, true, false}, {"FLR", 1, false, true, true},
            {"FRC", 1, false, true, true}, {"KIL", 1, false, false, true}, {"LG2", 1, true, true, true},
            {"LIT", 1, false, true, true}, {"LOG", 1, true, true, false}, {"LRP", 3, false, false, true},
            {"MAD", 3, false, true, true}, {"MAX", 2, false, true, true}, {"MIN", 2, false, true, true},
            {"MOV", 1, false, true, true}, {"MUL", 2, false, true, true}, {"POW", 2, true, true, true},
            {"RCP", 1, true, true, true}, {"RSQ", 1, true, true, true}, {"SCS", 1, true, false, true},
            {"SGE", 2, false, true, true}, {"SIN", 1, true, false, true}, {"SLT", 2, false, true, true},
            {"SUB", 2, false, true, true}, {"SWZ", 1, false, true, true}, {"TEX", 1, false, false, true},
            {"TXB", 1, false, false, true}, {"TXP", 1, false, false, true}, {"XPD", 2, false, true, true},
        };
        const Def* def = nullptr;
        for (const Def& d : kDefs)
            if (op_is(d.name)) def = &d;
        if (!def || !(vp() ? def->vp : def->fp)) return error("unknown instruction");
        next();
        ++out.use.instructions;
        if (out.use.instructions > lim.instructions) return error(at, "too many instructions");
        const bool tex = op_is("TEX") || op_is("TXB") || op_is("TXP") || op_is("KIL");
        if (!vp()) {
            if (tex) {
                if (++out.use.tex > lim.tex) return error(at, "too many texture instructions");
            } else if (++out.use.alu > lim.alu) {
                return error(at, "too many ALU instructions");
            }
        }

        if (op_is("KIL")) {
            Src a;
            if (!src(a, false) || !expect(';')) return false;
            uses_kill = true;
            const uint32_t t = scratch[0];
            m.emit(Op::kSlt, rdst(t), a, msrc(m.imm_f(0, 0, 0, 0)));
            m.emit(Op::kOr, rdst(t, 3), rsrc(t, swz(0, 1, 0, 1)), rsrc(t, swz(2, 3, 2, 3)));
            m.emit(Op::kOr, rdst(t, 1), rsrc(t, kSwzX), rsrc(t, swz_rep(1)));
            m.emit(Op::kKill, {}, rsrc(t, kSwzX));
            return true;
        }

        Dst d;
        if (op_is("ARL")) {
            if (tok.t != T::kIdent) return error("expected an address register");
            Sym* a = find(tok.pos, tok.len);
            if (!a || a->kind != SymKind::kAddress) return error("expected an address register");
            next();
            if (!address_comp() || !expect(',')) return false;
            Src x;
            if (!src(x, true) || !expect(';')) return false;
            m.emit(Op::kFloor, rdst(scratch[0], 1), x);
            m.emit(Op::kF2I, rdst(a->reg, 1), rsrc(scratch[0], kSwzX));
            return true;
        }
        if (!dst(d) || !expect(',')) return false;
        const Dst fd = final_dst(d, sat);

        if (op_is("SWZ")) {
            Src a;
            bool neg = false;
            if (accept('-')) neg = true;
            else accept('+');
            if (!src_reg(a)) return false;
            // Extended swizzle: four [-](0|1|x|y|z|w) selectors
            uint8_t from_src = 0, sel[4] = {0, 0, 0, 0};
            float sign[4], k[4] = {0, 0, 0, 0};
            int set = 0;
            for (uint32_t c = 0; c < 4; ++c) {
                if (!expect(',')) return false;
                bool cn = false;
                if (accept('-')) cn = true;
                else accept('+');
                sign[c] = (cn != neg) ? -1.0f : 1.0f;
                if (tok.t == T::kNum && tok.integer && (tok.num == 0.0f || tok.num == 1.0f)) {
                    k[c] = cn ? -tok.num : tok.num;
                    next();
                } else if (tok.t == T::kIdent && tok.len == 1 && swizzle_letter(s[tok.pos], sel[c], set)) {
                    from_src |= static_cast<uint8_t>(1u << c);
                    next();
                } else {
                    return error("invalid extended swizzle selector");
                }
            }
            if (!expect(';')) return false;
            const uint32_t t = scratch[1];
            a.swizzle = swz(sel[0], sel[1], sel[2], sel[3]);
            if (from_src)
                m.emit(Op::kMul, rdst(t, from_src), a, msrc(m.imm_f(sign[0], sign[1], sign[2], sign[3])));
            if (from_src != kMaskAll)
                m.emit(Op::kMov, rdst(t, static_cast<uint8_t>(kMaskAll & ~from_src)), msrc(m.imm_f(k[0], k[1], k[2], k[3])));
            store(fd, t);
            return true;
        }

        Src a[3];
        for (uint32_t k = 0; k < def->srcs; ++k) {
            if (k && !expect(',')) return false;
            if (!src(a[k], def->scalar)) return false;
        }
        if (op_is("TEX") || op_is("TXB") || op_is("TXP")) {
            if (!expect(',')) return false;
            uint32_t unit = 0;
            if (!expect_word("texture")) return false;
            if (!opt_index(unit, lim.tex_units) || !expect(',')) return false;
            TexTarget tgt;
            const uint32_t ta = tok.pos;
            if (accept_word("1D")) tgt = TexTarget::k1D;
            else if (accept_word("2D")) tgt = TexTarget::k2D;
            else if (accept_word("3D")) tgt = TexTarget::k3D;
            else if (accept_word("CUBE")) tgt = TexTarget::kCube;
            else if (lim.rect && accept_word("RECT")) tgt = TexTarget::kRect;
            else if (shadow && accept_word("SHADOW1D")) tgt = TexTarget::kShadow1D;
            else if (shadow && accept_word("SHADOW2D")) tgt = TexTarget::kShadow2D;
            else if (shadow && lim.rect && accept_word("SHADOWRECT")) tgt = TexTarget::kShadowRect;
            else return error("invalid texture target");
            if (!expect(';')) return false;
            if (unit >= tex_target.size() && !tex_target.resize(unit + 1)) return error("out of memory");
            const uint8_t code = static_cast<uint8_t>(static_cast<uint8_t>(tgt) + 1u);
            if (tex_target[unit] && tex_target[unit] != code) return error(ta, "texture image unit used with two targets");
            tex_target[unit] = code;
            out.tex_units |= 1u << unit;
            m.sampler(static_cast<uint8_t>(unit), tgt);
            // A coordinate computed since the last indirection starts a new one
            if (written_temp(a[0])) {
                ++out.use.tex_indirections;
                for (uint8_t& w : written) w = 0;
            }
            if (out.use.tex_indirections > lim.tex_indirections) return error(at, "too many texture indirections");
            const uint32_t t = scratch[1];
            Op op = op_is("TEX") ? Op::kTex : op_is("TXB") ? Op::kTxb : Op::kTxp;
            if (tgt == TexTarget::kCube && op == Op::kTxp) op = Op::kTex;
            // The depth reference is the third coordinate, the IR has it after the coordinates
            const Src crd = tgt == TexTarget::kShadow1D ? swizzled(a[0], swz(0, 2, 2, 3)) : a[0];
            Inst& in = m.emit(op, rdst(t), crd, op == Op::kTxb ? swizzled(a[0], swz_rep(3)) : Src{});
            in.unit = static_cast<uint8_t>(unit), in.target = tgt;
            store(fd, t);
            if (fd.file == File::kTemp) note_write(fd.index);
            return true;
        }
        if (!expect(';')) return false;

        const uint32_t t = scratch[1];
        const Src one = msrc(m.imm_f(1.0f, 1.0f, 1.0f, 1.0f)), zero = msrc(m.imm_f(0, 0, 0, 0));
        if (op_is("ABS")) {
            Src x = a[0];
            x.abs = true, x.neg = false;
            m.emit(Op::kMov, fd, x);
        } else if (op_is("ADD")) {
            m.emit(Op::kAdd, fd, a[0], a[1]);
        } else if (op_is("SUB")) {
            m.emit(Op::kAdd, fd, a[0], neg(a[1]));
        } else if (op_is("MUL")) {
            m.emit(Op::kMul, fd, a[0], a[1]);
        } else if (op_is("MAD")) {
            m.emit(Op::kMad, fd, a[0], a[1], a[2]);
        } else if (op_is("MAX")) {
            m.emit(Op::kMax, fd, a[0], a[1]);
        } else if (op_is("MIN")) {
            m.emit(Op::kMin, fd, a[0], a[1]);
        } else if (op_is("MOV")) {
            m.emit(Op::kMov, fd, a[0]);
        } else if (op_is("DP3")) {
            m.emit(Op::kDp3, fd, a[0], a[1]);
        } else if (op_is("DP4")) {
            m.emit(Op::kDp4, fd, a[0], a[1]);
        } else if (op_is("DPH")) {
            m.emit(Op::kDp3, rdst(t, 1), a[0], a[1]);
            m.emit(Op::kAdd, fd, rsrc(t, kSwzX), swizzled(a[1], swz_rep(3)));
        } else if (op_is("DST")) {
            m.emit(Op::kMov, rdst(t, 1), one);
            m.emit(Op::kMul, rdst(t, 2), a[0], a[1]);
            m.emit(Op::kMov, rdst(t, 4), a[0]);
            m.emit(Op::kMov, rdst(t, 8), a[1]);
            store(fd, t);
        } else if (op_is("EX2")) {
            m.emit(Op::kExp2, fd, a[0]);
        } else if (op_is("LG2")) {
            Src x = a[0];
            x.abs = true, x.neg = false;
            m.emit(Op::kLog2, fd, x);
        } else if (op_is("RCP")) {
            m.emit(Op::kRcp, fd, a[0]);
        } else if (op_is("RSQ")) {
            Src x = a[0];
            x.abs = true, x.neg = false;
            m.emit(Op::kRsq, fd, x);
        } else if (op_is("POW")) {
            m.emit(Op::kPow, fd, a[0], a[1]);
        } else if (op_is("FLR")) {
            m.emit(Op::kFloor, fd, a[0]);
        } else if (op_is("FRC")) {
            // FRC is [0, 1) (ARB_fragment_program 3.11.5.11), the IR's Fract may give 1.0
            m.emit(Op::kFract, rdst(t), a[0]);
            m.emit(Op::kMin, fd, rsrc(t), msrc(m.imm_u(0x3f7fffffu, 0x3f7fffffu, 0x3f7fffffu, 0x3f7fffffu)));
        } else if (op_is("SGE")) {
            set_on(Op::kSge, fd, a[0], a[1]);
        } else if (op_is("SLT")) {
            set_on(Op::kSlt, fd, a[0], a[1]);
        } else if (op_is("EXP")) {
            // (2^floor(x), x - floor(x), 2^x, 1)
            const uint32_t f = scratch[2];
            m.emit(Op::kFloor, rdst(f, 1), a[0]);
            m.emit(Op::kExp2, rdst(t, 1), rsrc(f, kSwzX));
            m.emit(Op::kAdd, rdst(t, 2), a[0], neg(rsrc(f, kSwzX)));
            m.emit(Op::kExp2, rdst(t, 4), a[0]);
            m.emit(Op::kMov, rdst(t, 8), one);
            store(fd, t);
        } else if (op_is("LOG")) {
            // x = |s|: (floor(log2 x), x / 2^floor(log2 x), log2 x, 1)
            Src x = a[0];
            x.abs = true, x.neg = false;
            const uint32_t f = scratch[2];
            m.emit(Op::kLog2, rdst(f, 1), x);
            m.emit(Op::kFloor, rdst(f, 2), rsrc(f, kSwzX));
            m.emit(Op::kExp2, rdst(f, 4), rsrc(f, swz_rep(1)));
            m.emit(Op::kMov, rdst(t, 1), rsrc(f, swz_rep(1)));
            m.emit(Op::kDiv, rdst(t, 2), x, rsrc(f, swz_rep(2)));
            m.emit(Op::kMov, rdst(t, 4), rsrc(f, kSwzX));
            m.emit(Op::kMov, rdst(t, 8), one);
            store(fd, t);
        } else if (op_is("LIT")) {
            // (1, max(x, 0), x > 0 ? max(y, 0)^clamp(w, -128, 128) : 0, 1)
            const uint32_t f = scratch[2];
            m.emit(Op::kMax, rdst(f, 3), a[0], zero);
            m.emit(Op::kMax, rdst(f, 8), a[0], msrc(m.imm_f(-128.0f, -128.0f, -128.0f, -128.0f)));
            m.emit(Op::kMin, rdst(f, 8), rsrc(f), msrc(m.imm_f(128.0f, 128.0f, 128.0f, 128.0f)));
            m.emit(Op::kPow, rdst(f, 4), rsrc(f, swz_rep(1)), rsrc(f, swz_rep(3)));
            m.emit(Op::kSeq, rdst(scratch[0], 2), rsrc(f, swz_rep(3)), zero); // 0^0 is 1
            m.emit(Op::kSel, rdst(f, 4), rsrc(scratch[0], swz_rep(1)), one, rsrc(f, swz_rep(2)));
            m.emit(Op::kSgt, rdst(scratch[0], 1), a[0], zero);
            m.emit(Op::kMov, rdst(t, 9), one);
            m.emit(Op::kMov, rdst(t, 2), rsrc(f, kSwzX));
            m.emit(Op::kSel, rdst(t, 4), rsrc(scratch[0], kSwzX), rsrc(f, swz_rep(2)), zero);
            store(fd, t);
        } else if (op_is("XPD")) {
            m.emit(Op::kMul, rdst(t, 7), swizzled(a[0], swz(2, 0, 1, 3)), swizzled(a[1], swz(1, 2, 0, 3)));
            m.emit(Op::kMad, rdst(t, 7), swizzled(a[0], swz(1, 2, 0, 3)), swizzled(a[1], swz(2, 0, 1, 3)), neg(rsrc(t)));
            Dst x = fd;
            x.mask &= 7;
            if (x.mask) store(x, t);
        } else if (op_is("CMP")) {
            m.emit(Op::kSlt, rdst(scratch[0], fd.mask), a[0], zero);
            m.emit(Op::kSel, fd, rsrc(scratch[0]), a[1], a[2]);
        } else if (op_is("LRP")) {
            m.emit(Op::kAdd, rdst(t), a[1], neg(a[2]));
            m.emit(Op::kMad, fd, a[0], rsrc(t), a[2]);
        } else if (op_is("SIN")) {
            m.emit(Op::kSin, fd, a[0]);
        } else if (op_is("COS")) {
            m.emit(Op::kCos, fd, a[0]);
        } else if (op_is("SCS")) {
            Dst x = fd;
            x.mask &= 3;
            if (!x.mask) return true;
            m.emit(Op::kCos, rdst(t, 1), a[0]);
            m.emit(Op::kSin, rdst(t, 2), a[0]);
            store(x, t);
        }
        return true;
    }

    // --- Declarations and options ---
    bool option() {
        const uint32_t at = tok.pos;
        if (seen_statement) return error("options must precede all other statements");
        if (tok.t != T::kIdent) return error("expected an option name");
        auto fog = [&](Fog f) {
            if (vp()) return error(at, "fog options require a fragment program");
            if (out.fog != Fog::kNone) return error(at, "conflicting fog options");
            out.fog = f;
            return true;
        };
        if (accept_word("ARB_position_invariant")) {
            if (!vp()) return error(at, "ARB_position_invariant requires a vertex program");
            out.position_invariant = true;
        } else if (accept_word("ARB_fog_exp")) {
            if (!fog(Fog::kExp)) return false;
        } else if (accept_word("ARB_fog_exp2")) {
            if (!fog(Fog::kExp2)) return false;
        } else if (accept_word("ARB_fog_linear")) {
            if (!fog(Fog::kLinear)) return false;
        } else if (is("ARB_precision_hint_fastest") || is("ARB_precision_hint_nicest")) {
            if (vp()) return error("precision hints require a fragment program");
            const uint8_t hint = is("ARB_precision_hint_nicest") ? 2 : 1;
            if (precision && precision != hint) return error("conflicting precision hints");
            precision = hint;
            next();
        } else if (accept_word("ARB_fragment_program_shadow")) {
            if (vp()) return error(at, "ARB_fragment_program_shadow requires a fragment program");
            shadow = true;
        } else if (is("ARB_fragment_coord_origin_upper_left") || is("ARB_fragment_coord_pixel_center_integer")) {
            if (vp()) return error("fragment coordinate options require a fragment program");
            (is("ARB_fragment_coord_origin_upper_left") ? out.origin_upper_left : out.pixel_center_integer) = true;
            next();
        } else if (accept_word("ARB_draw_buffers")) {
            if (vp()) return error(at, "ARB_draw_buffers requires a fragment program");
            out.draw_buffers = true;
        } else {
            return error("unsupported option");
        }
        return expect(';');
    }

    bool statement() {
        if (is("OPTION")) {
            next();
            return option();
        }
        seen_statement = true;
        if (accept_word("TEMP")) {
            do {
                Sym* y;
                if (!declare(SymKind::kTemp, 0, y)) return false;
                y->reg = m.temp();
                if (++out.use.temps > lim.temps) return error("too many temporaries");
            } while (accept(','));
            return expect(';');
        }
        if (is("ADDRESS")) {
            if (!vp()) return error("address registers require a vertex program");
            next();
            do {
                Sym* y;
                if (!declare(SymKind::kAddress, 0, y)) return false;
                y->reg = m.temp();
                if (++out.use.address > lim.address) return error("too many address registers");
            } while (accept(','));
            return expect(';');
        }
        if (accept_word("ATTRIB")) {
            Sym* y;
            if (!declare(SymKind::kAttrib, 0, y)) return false;
            const uint32_t sym = static_cast<uint32_t>(y - syms.data());
            if (!expect('=')) return false;
            File f;
            uint32_t reg;
            if (!attrib_binding(tok.pos, f, reg)) return false;
            syms[sym].file = f, syms[sym].reg = reg;
            return expect(';');
        }
        if (accept_word("PARAM")) return decl_param() && expect(';');
        if (accept_word("OUTPUT")) {
            Sym* y;
            if (!declare(SymKind::kOutput, 0, y)) return false;
            const uint32_t sym = static_cast<uint32_t>(y - syms.data());
            if (!expect('=')) return false;
            uint32_t reg;
            bool via_temp;
            if (!result_binding(tok.pos, reg, via_temp)) return false;
            syms[sym].reg = reg, syms[sym].out_temp = via_temp;
            return expect(';');
        }
        if (accept_word("ALIAS")) {
            Sym* y;
            if (!declare(SymKind::kAlias, 0, y)) return false;
            const uint32_t sym = static_cast<uint32_t>(y - syms.data());
            if (!expect('=')) return false;
            if (tok.t != T::kIdent) return error("expected an identifier");
            Sym* target = find(tok.pos, tok.len);
            if (!target) return error("undefined identifier");
            syms[sym].reg = static_cast<uint32_t>(target - syms.data());
            next();
            return expect(';');
        }
        if (tok.t == T::kIdent) return instruction();
        return error("unexpected token");
    }

    // Position transform of ARB_position_invariant matching fixed-function vertex processing
    void position_invariant() {
        const uint32_t pos = m.input(Sem::kGeneric, 0);
        out.attr_conv |= 1u;
        auto columns = [&](uint8_t mat) {
            uint32_t first = 0;
            for (uint32_t c = 0; c < 4; ++c) {
                Param p;
                p.kind = ParamKind::kState, p.state.kind = StateKind::kMatrix, p.state.a = mat, p.state.b = 2;
                p.state.c = static_cast<uint8_t>(c);
                const uint32_t k = inline_param(p);
                if (!c) first = k;
            }
            return first;
        };
        auto transform = [&](uint32_t first, const Dst& d) {
            const uint32_t t = scratch[1];
            m.emit(Op::kMul, rdst(t), csrc(0, first), isrc(pos, kSwzX));
            for (uint8_t c = 1; c < 4; ++c) m.emit(Op::kMad, rdst(t), csrc(0, first + c), isrc(pos, swz_rep(c)), rsrc(t));
            m.emit(Op::kMov, d, rsrc(t));
        };
        transform(columns(kMatMvp), odst(m.output(Sem::kPosition)));
        // User clip planes apply to position-invariant programs: distances to the eye-space position
        const uint32_t eye = m.temp();
        transform(columns(kMatModelView), rdst(eye));
        for (uint32_t k = 0; k < lim.clip_planes; ++k) {
            Param p;
            p.kind = ParamKind::kState, p.state.kind = StateKind::kClipPlane, p.state.index = static_cast<uint16_t>(k);
            const uint32_t o = m.output(Sem::kClipDist, static_cast<uint8_t>(k / 4));
            m.emit(Op::kDp4, odst(o, static_cast<uint8_t>(1u << (k % 4))), rsrc(eye), csrc(0, inline_param(p)));
        }
    }

    // Fog of OPTION ARB_fog_* blended into the colour c (ARB_fragment_program section 3.11.4.3)
    void apply_fog(uint32_t c) {
        Param fp;
        fp.kind = ParamKind::kState, fp.state.kind = StateKind::kFogParams;
        const Src params = csrc(0, inline_param(fp));
        Param fc;
        fc.kind = ParamKind::kState, fc.state.kind = StateKind::kFogColor;
        const Src color = csrc(0, inline_param(fc));
        Src z = isrc(m.input(Sem::kFog), kSwzX);
        z.abs = true;
        const uint32_t f = scratch[2];
        switch (out.fog) {
        case Fog::kLinear: // (end - z) * scale
            m.emit(Op::kAdd, rdst(f, 1), swizzled(params, swz_rep(2)), neg(z));
            m.emit(Op::kMul, Dst{File::kTemp, 1, true, 0, f, kNoRel}, rsrc(f, kSwzX), swizzled(params, swz_rep(3)));
            break;
        case Fog::kExp: // 2^(-density * z * log2(e))
            m.emit(Op::kMul, rdst(f, 1), swizzled(params, kSwzX), z);
            m.emit(Op::kMul, rdst(f, 1), rsrc(f, kSwzX), msrc(m.imm_f(-1.44269504f, 0, 0, 0), kSwzX));
            m.emit(Op::kExp2, Dst{File::kTemp, 1, true, 0, f, kNoRel}, rsrc(f, kSwzX));
            break;
        default: // 2^(-(density * z)^2 * log2(e))
            m.emit(Op::kMul, rdst(f, 1), swizzled(params, kSwzX), z);
            m.emit(Op::kMul, rdst(f, 1), rsrc(f, kSwzX), rsrc(f, kSwzX));
            m.emit(Op::kMul, rdst(f, 1), rsrc(f, kSwzX), msrc(m.imm_f(-1.44269504f, 0, 0, 0), kSwzX));
            m.emit(Op::kExp2, Dst{File::kTemp, 1, true, 0, f, kNoRel}, rsrc(f, kSwzX));
            break;
        }
        // c.rgb = mix(fog colour, c.rgb, f)
        m.emit(Op::kAdd, rdst(scratch[1], 7), rsrc(c), neg(color));
        m.emit(Op::kMad, rdst(c, 7), rsrc(scratch[1]), rsrc(f, kSwzX), color);
    }

    bool finish() {
        if (out.params.size() > lim.params) return error(0, "too many program parameters");
        if (vp() && out.position_invariant) position_invariant();
        for (const OutCopy& c : copies) {
            if (c.fog) apply_fog(c.temp);
            const uint8_t mask = m.outputs[c.out].mask;
            m.emit(Op::kMov, odst(c.out, mask), c.src_comp == 0xff ? rsrc(c.temp) : rsrc(c.temp, swz_rep(c.src_comp)));
        }
        if (vp()) {
            if (out.position_invariant && (out.attr_generic & 1u))
                return error(0, "generic attribute 0 aliases the invariant position");
        } else {
            m.color0_all = !out.draw_buffers;
            m.early_depth = !uses_kill && !writes_depth;
        }
        out.use.params = static_cast<uint32_t>(out.params.size());
        if (out.use.params > lim.param_slots) return error(0, "too many program parameters");
        if (!out.params.empty()) m.cbuf(0, out.use.params);
        if (out.use.tex_indirections == 0 && out.use.tex) out.use.tex_indirections = 1;
        if (m.failed() || out.params.failed()) return error(0, "out of memory");
        const char* why = nullptr;
        if (!validate(m, &why)) return error(0, why ? why : "invalid program");
        return true;
    }

    bool run() {
        const char* hdr = vp() ? "!!ARBvp1.0" : "!!ARBfp1.0";
        for (uint32_t k = 0; k < 10; ++k)
            if (k >= n || s[k] != hdr[k]) return error(0, "invalid program header");
        i = 10;
        for (uint32_t& r : scratch) r = m.temp();
        next();
        while (!failed) {
            if (tok.t == T::kEnd) return error("missing END");
            if (is("END")) break;
            if (!statement()) return false;
        }
        return !failed && finish();
    }
};

} // namespace

bool compile(Stage stage, const char* src, size_t len, const Limits& lim, Program& out) {
    out.ok = false;
    out.stage = stage;
    out.m = Module{};
    out.m.stage = stage;
    out.params.clear();
    out.use = Usage{};
    out.err.clear();
    out.err_pos = 0;
    out.attr_conv = out.attr_generic = out.tex_units = 0;
    out.position_invariant = out.draw_buffers = false;
    out.fog = Fog::kNone;
    Parser p(stage, src, len, lim, out);
    out.ok = p.run();
    if (out.ok) out.err.clear();
    if (out.err.empty()) out.err.push('\0');
    return out.ok;
}

} // namespace gpu::shader::arb
