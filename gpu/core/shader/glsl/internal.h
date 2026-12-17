// GLSL compiler internals: types, AST, symbols, diagnostics and shared helpers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/glsl.h"

namespace gpu::shader::glsl {

constexpr uint32_t kNone = 0xffffffffu;

enum class Base : uint8_t { kError, kVoid, kBool, kInt, kUint, kFloat, kSampler, kStruct };
enum class Samp : uint8_t {
    k1D, k2D, k3D, kCube, k1DShadow, k2DShadow, k2DRect, k2DRectShadow, kCubeShadow,
    k1DArray, k2DArray, k1DArrayShadow, k2DArrayShadow, k2DMS, k2DMSArray, kBuffer, kCubeArray, kCubeArrayShadow,
};

// Interned list of n array dimensions; equal lists share storage (util.cc)
const int32_t* intern_dims(const int32_t* d, uint32_t n);

struct Type {
    Base base = Base::kVoid;
    uint8_t rows = 1, cols = 1; // vector size or matrix rows; matrix columns
    Samp samp = Samp::k2D;
    Base ret = Base::kFloat; // component type a sampler returns
    uint32_t nmore = 0;      // dimensions in more
    uint32_t strct = 0;
    int32_t array = 0; // 0 none, > 0 size, -1 unsized; the innermost dimension
    int32_t outer = 0; // the same for the dimension around array (arrays of arrays, arrays of interface blocks)
    const int32_t* more = nullptr; // further dimensions around outer, outermost first (interned)

    bool operator==(const Type& o) const {
        if (base != o.base || rows != o.rows || cols != o.cols || samp != o.samp || ret != o.ret || strct != o.strct ||
            array != o.array || outer != o.outer || nmore != o.nmore)
            return false;
        for (uint32_t i = 0; i < nmore; ++i)
            if (more[i] != o.more[i]) return false;
        return true;
    }
    bool err() const { return base == Base::kError; }
    bool arr() const { return array != 0; }
    bool integer() const { return base == Base::kInt || base == Base::kUint; }
    bool numeric() const { return integer() || base == Base::kFloat; }
    bool basic() const { return base == Base::kBool || numeric(); }
    bool scalar() const { return !array && basic() && rows == 1 && cols == 1; }
    bool vector() const { return !array && basic() && rows > 1 && cols == 1; }
    bool matrix() const { return !array && cols > 1; }
    bool same_dims(const Type& o) const {
        if (array != o.array || outer != o.outer || nmore != o.nmore) return false;
        for (uint32_t i = 0; i < nmore; ++i)
            if (more[i] != o.more[i]) return false;
        return true;
    }
    bool unsized() const { return length() < 0; } // only the outermost dimension may be unsized
    uint32_t dims() const { return (array != 0) + (outer != 0) + nmore; }
    // The type an index selects from an array
    Type elem() const {
        Type t = *this;
        if (nmore) t.more = nmore > 1 ? more + 1 : nullptr, --t.nmore;
        else (t.outer ? t.outer : t.array) = 0;
        return t;
    }
    int32_t length() const { return nmore ? more[0] : outer ? outer : array; }
    uint32_t count() const {
        uint32_t n = (array > 0 ? static_cast<uint32_t>(array) : 1u) * (outer > 0 ? static_cast<uint32_t>(outer) : 1u);
        for (uint32_t i = 0; i < nmore; ++i) n *= more[i] > 0 ? static_cast<uint32_t>(more[i]) : 1u;
        return n;
    }
    // An array of n of this type (n < 0: unsized)
    Type array_of(int32_t n) const {
        Type t = *this;
        if (!array) {
            t.array = n;
        } else if (!outer) {
            t.outer = n;
        } else {
            Vec<int32_t> d;
            const int32_t* m = d.push(n) && d.append(more, nmore) ? intern_dims(d.data(), static_cast<uint32_t>(d.size())) : nullptr;
            if (!m) t.base = Base::kError; // out of memory
            else t.more = m, t.nmore = static_cast<uint32_t>(d.size());
        }
        return t;
    }
    // This type with its outermost dimension of size n
    Type with_length(int32_t n) const { return elem().array_of(n); }
    // Dimension i, counted from the outermost
    int32_t dim(uint32_t i) const {
        const uint32_t d = dims();
        if (i >= d) return 0;
        if (i < nmore) return more[i];
        return i + 1 < d ? outer : array;
    }
    Type with_dim(uint32_t i, int32_t n) const { return i ? elem().with_dim(i - 1, n).array_of(length()) : with_length(n); }
    // An array of this type with the dimensions of d around its own
    Type wrap(const Type& d) const {
        Type t = *this;
        for (uint32_t i = d.dims(); i-- > 0;) t = t.array_of(d.dim(i));
        return t;
    }
    Type base_elem() const {
        Type t = *this;
        t.array = t.outer = 0, t.more = nullptr, t.nmore = 0;
        return t;
    }
    Type col() const {
        Type t = *this;
        t.cols = 1;
        return t;
    }
    Type with(Base b) const {
        Type t = *this;
        t.base = b;
        return t;
    }
};

inline Type mk(Base b, uint8_t rows = 1, uint8_t cols = 1) {
    Type t;
    t.base = b, t.rows = rows, t.cols = cols;
    return t;
}
inline Type mk_samp(Samp s, Base ret = Base::kFloat) {
    Type t = mk(Base::kSampler);
    t.samp = s, t.ret = ret;
    return t;
}
inline Type mk_struct(uint32_t s) {
    Type t = mk(Base::kStruct);
    t.strct = s;
    return t;
}
inline Type err_type() { return mk(Base::kError); }

// kFragOut: user-defined fragment shader output. kGeomIn: geometry shader input, an array of one element per vertex
enum class Qual : uint8_t { kNone, kConst, kAttribute, kUniform, kVarying, kFragOut, kIn, kOut, kInout, kGeomIn };

// Built-in variables with special IR semantics
enum class Bi : uint8_t {
    kNone, kState, // kState: built-in uniform or constant without special handling
    kPosition, kPointSize, kClipVertex, kFrontColor, kBackColor, kFrontSecondaryColor, kBackSecondaryColor,
    kTexCoord, kFogFragCoord, kFragCoord, kFrontFacing, kPointCoord, kFragColor, kFragData, kFragDepth,
    kSampleId, kSamplePos, kSampleMask,
    kColor, kSecondaryColor, // FS inputs
    kAttrib,                 // VS built-in attribute; location in Symbol::loc
    kInstanceId,             // GL_ARB_draw_instanced
    kVertexId, kClipDistance, // GLSL 1.30
    kCullDistance,           // GL_ARB_cull_distance
    kPrimitiveIdIn, kPrimitiveId, kLayer, // GLSL 1.50
    kViewport,               // GL_ARB_viewport_array
    kDrawParam,              // GL_ARB_shader_draw_parameters: uniforms listed as attributes
};

namespace detail {

struct Member {
    uint32_t name;
    Type type;
    bool row_major = false; // matrices of a uniform block member
    uint32_t offset = kNone, align = 0; // layout(offset, align) of a uniform block member
};

struct Struct {
    uint32_t name;
    uint32_t first, count; // into Shader::members
};

// layout(std140 / shared / packed) uniform Name { ... } [instance[array]]; every packing uses the std140 layout
enum class Packing : uint8_t { kNone, kShared, kPacked, kStd140 };
struct Block {
    uint32_t name;
    uint32_t strct;         // members
    Type arr = mk(Base::kVoid); // dimensions of the instance array, none without an array
    bool instance = false;  // members are accessed through an instance name
    Packing packing = Packing::kShared;
    uint32_t sym = 0;       // the instance, or the first member's symbol
    uint32_t binding = kNone; // layout(binding) of the first instance
};

// in / out Name { ... } [instance[array]]; every member is a symbol of its own called "Name.member"
struct IoBlock {
    uint32_t name;
    Qual qual = Qual::kNone;
    Type arr = mk(Base::kVoid); // dimensions of the instance array, none without an array
    bool instance = false;
    uint32_t first = 0, count = 0; // symbols of the members
};

constexpr uint8_t kNoComp = 0xff;

// Symbol flags
constexpr uint16_t kSymInvariant = 1, kSymCentroid = 2, kSymWritten = 4, kSymGlobal = 8, kSymBuiltin = 16,
                   kSymParam = 32, kSymReadOnly = 64, kSymDynIndex = 128, kSymUsed = 256, kSymInitialized = 512,
                   kSymFlat = 1024, kSymNoPersp = 2048, kSymSmooth = 4096;
constexpr uint16_t kSymInterp = kSymFlat | kSymNoPersp | kSymSmooth;

struct Symbol {
    uint32_t name;
    Type type;
    Qual qual = Qual::kNone;
    Bi bi = Bi::kNone;
    uint16_t flags = 0;
    uint32_t value = kNone; // const pool offset: const value or uniform initializer
    int32_t max_index = -1; // highest constant array index used
    int32_t max_vertex = -1; // highest vertex number used, of a geometry shader input
    bool hidden = false;     // left out of a gl_PerVertex redeclaration
    uint32_t loc = kNone;   // built-in attribute location, or layout(location) of a user input / output
    uint8_t index = 0;      // layout(index) of a fragment output
    uint8_t comp = kNoComp; // layout(component) of an input or output
    uint32_t binding = kNone; // layout(binding) of a sampler
    uint32_t xfb_offset = kNone; // layout(xfb_offset) of an output
    uint8_t xfb_buffer = 0;
    uint32_t line = 0;
    uint32_t block = kNone, memb = kNone; // uniform block and the member declared without an instance name
    uint32_t io_block = kNone, io_name = kNone; // interface block and the member's own name
};

enum class NK : uint8_t {
    // expressions
    kConst, kVar, kIndex, kSwizzle, kField, kUnary, kBinary, kAssign, kCond, kComma, kAnd, kOr, kCall, kIntrin, kCtor, kIoBlock,
    // statements
    kBlock, kDecl, kExpr, kIf, kFor, kDo, kBreak, kCont, kReturn, kDiscard, kSwitch, kCase,
};

enum Uop : uint8_t { kNeg, kNot, kBitNot, kPreInc, kPreDec, kPostInc, kPostDec };
inline bool is_incdec(uint8_t op) { return op >= kPreInc; }
enum Bop : uint8_t {
    kAssignOp, kAdd, kSub, kMul, kDiv, kLt, kGt, kLe, kGe, kEq, kNe, kXor, kMod, kShl, kShr, kBitAnd, kBitOr, kBitXor,
};

// kConst: a = const offset. kVar: a = symbol. kIndex: a base, b index. kSwizzle: a base, b packed swizzle, op count.
// kField: a base, b member. kUnary: op, a. kBinary/kAssign: op, a, b. kCond: a ? b : c. kComma/kAnd/kOr: a, b.
// kCall: a function, b list, c count. kIntrin: op intrinsic, b list, c count. kCtor: b list, c count.
// kIoBlock: a interface block, b index of the instance, c the kIoBlock node of the outer indices; only until a member
// is selected.
// kBlock: b list, c count. kDecl: a symbol, b initializer. kExpr: a. kIf: a cond, b then, c else.
// kFor: a init, b cond, c step, d body. kDo: a body, b cond. kReturn: a value.
// kSwitch: a selector, b list of statements and kCase labels, c count. kCase: a constant, kNone for default.
struct Node {
    NK kind;
    uint8_t op = 0;
    uint16_t col = 0;
    Type type;
    uint32_t a = kNone, b = kNone, c = kNone, d = kNone;
    uint32_t line = 0;
};

constexpr uint8_t kFnDefined = 1, kFnWritesGlobals = 2, kFnUsed = 4;
constexpr uint8_t kFnVisible = 8; // declared in the compilation unit being parsed

struct Function {
    uint32_t name;
    Type ret;
    uint32_t params, nparams; // symbol ids in Shader::lists
    uint32_t body = kNone;
    uint32_t line = 0;
    uint8_t flags = 0;
};

struct Edge {
    uint32_t from, to;
};

} // namespace detail

using namespace detail;

inline bool is_distance(Bi b) { return b == Bi::kClipDistance || b == Bi::kCullDistance; }

// Members of gl_PerVertex
inline bool per_vertex_member(Bi b) {
    return b == Bi::kPosition || b == Bi::kPointSize || is_distance(b) || b == Bi::kClipVertex || b == Bi::kFrontColor || b == Bi::kBackColor ||
           b == Bi::kFrontSecondaryColor || b == Bi::kBackSecondaryColor || b == Bi::kTexCoord || b == Bi::kFogFragCoord;
}

// Small string builder for diagnostics and names
struct Str {
    Vec<char> v;
    Str& operator<<(const char* s) {
        while (s && *s) v.push(*s++);
        return *this;
    }
    Str& operator<<(char c) {
        v.push(c);
        return *this;
    }
    Str& operator<<(uint32_t n);
    Str& operator<<(int32_t n);
    Str& put(const char* s, size_t n) {
        v.append(s, n);
        return *this;
    }
    const char* c_str() {
        v.push(0);
        v.pop();
        return v.data() ? v.data() : "";
    }
};

// Log line "FILE:LINE(COL): error: msg"
void diag(Vec<char>& log, bool error, uint32_t file, uint32_t line, uint32_t col, const char* msg);
void log_str(Vec<char>& log, const char* s);

// Type helpers
void type_str(const Shader& sh, const Type& t, Str& out);
constexpr uint8_t mask_n(uint32_t n) { return static_cast<uint8_t>((1u << n) - 1); } // the first n components
uint32_t slots(const Shader& sh, const Type& t);    // vec4 slots (samplers take none)
uint32_t samplers(const Shader& sh, const Type& t); // sampler leaves
uint32_t comps(const Shader& sh, const Type& t);    // flattened scalar components
bool has_sampler(const Shader& sh, const Type& t);
// located: structures matched by location may have different names
bool same_struct_types(const Shader& a, const Type& ta, const Shader& b, const Type& tb, bool located = false);
const Member& member(const Shader& sh, const Type& t, uint32_t i);

// std140 layout in bytes (GL_ARB_uniform_buffer_object); rowm: matrices are stored by rows
struct Std140 {
    uint32_t align = 4, size = 0, stride = 0; // stride: distance of array elements
};
Std140 std140(const Shader& sh, const Type& t, bool rowm);
// Distance between the elements of the outermost dimension of array t
uint32_t std140_stride(const Shader& sh, const Type& t, bool rowm);
uint32_t std140_offset(const Shader& sh, const Struct& s, uint32_t member, bool rowm);
bool has_base(const Shader& sh, const Type& t, Base b);

// Per-slot description of a type (in slot order)
struct SlotDesc {
    uint32_t comp; // first flattened component
    uint8_t n;     // components in the slot
    Base base;
};
void slot_list(const Shader& sh, const Type& t, Vec<SlotDesc>& out);

inline float u2f(uint32_t u) {
    float f;
    __builtin_memcpy(&f, &u, 4);
    return f;
}
inline uint32_t f2u(float f) {
    uint32_t u;
    __builtin_memcpy(&u, &f, 4);
    return u;
}

inline bool str_eq(const char* a, const char* b) {
    while (*a && *a == *b) ++a, ++b;
    return *a == *b;
}
inline bool str_eqn(const char* a, size_t n, const char* b) {
    for (size_t i = 0; i < n; ++i)
        if (a[i] != b[i]) return false;
    return !b[n];
}
inline bool starts_with(const char* s, const char* p) {
    while (*p)
        if (*s++ != *p++) return false;
    return true;
}

// Preprocessor tokens
enum class T : uint8_t {
    kEof, kIdent, kIntLit, kUintLit, kFloatLit, kNewline, kHash, kPaste, kOther, kEndMacro,
    kLParen, kRParen, kLBracket, kRBracket, kLBrace, kRBrace, kDot, kComma, kColon, kSemi, kQuestion,
    kPlus, kMinus, kStar, kSlash, kPercent, kLt, kGt, kLe, kGe, kEqEq, kNe, kAndAnd, kOrOr, kXorXor,
    kBang, kTilde, kAmp, kPipe, kCaret, kShl, kShr, kInc, kDec,
    kAssign, kAddAssign, kSubAssign, kMulAssign, kDivAssign, kModAssign, kShlAssign, kShrAssign,
    kAndAssign, kOrAssign, kXorAssign,
    kPragma, // #pragma debug / optimize: only allowed outside function definitions
    // keywords (classified after preprocessing)
    kAttribute, kConst, kUniform, kVarying, kCentroid, kInvariant, kBreak, kContinue, kDo, kFor, kWhile, kIf,
    kElse, kIn, kOut, kInout, kTrue, kFalse, kDiscard, kReturn, kStruct, kVoid, kPrecision, kLowp, kMediump,
    kHighp, kTypeName, kReserved, kFlat, kSmooth, kNoPerspective, kSwitch, kCase, kDefault, kLayout,
};

// kTokIo: 'in' / 'out' with GL_ARB_explicit_attrib_location enabled, usable as global storage qualifiers; kTokUint: integer
// with u suffix
constexpr uint8_t kTokSpace = 1, kTokBol = 2, kTokPainted = 4, kTokIo = 8, kTokUint = 16;

struct Token {
    T kind = T::kEof;
    uint8_t flags = 0;
    uint16_t file = 0;
    uint32_t line = 0, col = 0;
    uint32_t val = 0; // identifier name, literal bits, macro id, type keyword index
    uint32_t off = 0, len = 0;  // source range (raw tokens)
    uint32_t text = 0xffffffffu; // name holding the spelling of a pasted token
};

// Built-in type keywords (T::kTypeName, Token::val indexes kTypeNames)
struct TypeKw {
    const char* name;
    Type type;
    uint8_t avail; // kAv* below
};
constexpr uint8_t kAvDesktop = 1, kAvEs = 2, kAv120 = 4, kAv130 = 8, kAv140 = 16;
extern const TypeKw kTypeKws[];
extern const uint32_t kNumTypeKws;

// Preprocesses src into parser tokens (keywords classified); sets sh.version/es. False on error.
bool preprocess(Shader& sh, const char* src, size_t len, Vec<Token>& out, Vec<uint32_t>& extensions);
// Tokenizes builtin prelude text without directives.
bool tokenize_plain(Shader& sh, const char* src, size_t len, Vec<Token>& out);
uint32_t ext_id(const char* name); // known extension index or kNone
constexpr uint32_t kExtTexRect = 0, kExtDerivatives = 1, kExtDrawBuffers = 2, kExtInstanced = 3, kExtTexArray = 4, kExtTexLod = 5,
                   kExtExplicitAttribLoc = 6, kExtTexMs = 7, kExtUbo = 8, kExtFragCoord = 9, kExtCompat = 10, kExtBitEnc = 11, kExtTexGather = 12,
                   kExtTexLodq = 13, kExtTexLevels = 14, kExtCubeArray = 15, kExtUniformLoc = 16, kExtPacking = 17, kExtAoA = 18,
                   kExtSampleShading = 19, kExt420Pack = 20, kExtConsDepth = 21, kExtAmdConsDepth = 22, kExtSeparate = 23,
                   kExtEnhanced = 24, kExtDrawParams = 25, kExtViewport = 26, kExtFragLayer = 27, kExtVsLayer = 28,
                   kExtVsViewport = 29, kExtCullDist = 30, kNumExt = 31;

// Built-in functions
enum class In : uint8_t {
    kRadians, kDegrees, kSin, kCos, kTan, kAsin, kAcos, kAtan, kAtan2, kPow, kExp, kLog, kExp2, kLog2, kSqrt,
    kInvSqrt, kAbs, kSign, kFloor, kCeil, kFract, kMod, kMin, kMax, kClamp, kMix, kStep, kSmoothstep, kLength,
    kDistance, kDot, kCross, kNormalize, kFtransform, kFaceforward, kReflect, kRefract, kMatrixCompMult,
    kOuterProduct, kTranspose, kDeterminant, kInverse, kPackUnorm2x16, kPackSnorm2x16, kPackUnorm4x8,
    kPackSnorm4x8, kUnpackUnorm2x16, kUnpackSnorm2x16, kUnpackUnorm4x8, kUnpackSnorm4x8, kPackHalf2x16, kUnpackHalf2x16, kLessThan, kLessThanEqual, kGreaterThan, kGreaterThanEqual, kEqual, kNotEqual,
    kAny, kAll, kNot, kDFdx, kDFdy, kFwidth, kNoise1, kNoise2, kNoise3, kNoise4,
    kSinh, kCosh, kTanh, kAsinh, kAcosh, kAtanh, kTrunc, kRound, kIsnan, kIsinf, kModf, kMixSel, kBitcast,
    kEmitVertex, kEndPrimitive,
    kTex, // sampling: kTex + TexMode + kTexProj + kTexOffset
    kTexelFetch = kTex + 16, kTexelFetchOffset, kTexSize, kTexLevels, kTexLodq, kTexGather, kTexGatherOffset,
};
enum TexMode : uint8_t { kTexImplicit, kTexBias, kTexLod, kTexGrad };
constexpr uint8_t kTexProj = 4, kTexOffset = 8;
inline bool is_texture(In in) { return in >= In::kTex; }
// Argument index of the constant texel offset, 0 without one
inline uint32_t tex_offset_arg(In in) {
    if (in == In::kTexelFetchOffset) return 3;
    if (in == In::kTexGatherOffset) return 2;
    const uint32_t k = static_cast<uint32_t>(in) - static_cast<uint32_t>(In::kTex);
    if (in < In::kTex || k >= 16 || !(k & kTexOffset)) return 0;
    return (k & 3) == kTexGrad ? 4 : (k & 3) == kTexLod ? 3 : 2;
}

struct BuiltinMatch {
    In in;
    Type ret;
    Type params[5];
    uint32_t n;
    uint8_t conv_mask; // params needing an implicit conversion
};

// Resolves a built-in call by name; returns 0 no such function, 1 match, -1 no matching overload,
// -2 ambiguous, -3 not available in this stage/version (msg set).
int resolve_builtin(const Shader& sh, const char* name, const Type* args, uint32_t n, bool allow_conv,
                    const uint32_t* exts, BuiltinMatch& out, const char** msg);
bool is_builtin_fn(const char* name);
bool intrin_const_foldable(In in);
// Builtin declarations parsed before the user source
void prelude_text(const Shader& sh, Str& out);
Bi builtin_var(const Shader& sh, const char* name, uint32_t& loc, bool& readonly);

// Constant folding through lowering into a scratch module and evaluation; replaces node id with kConst.
bool fold_node(Shader& sh, uint32_t id);
// Expression without side effects (no assignment, increment or user function call)
bool pure_expr(const Shader& sh, uint32_t id);

// IR evaluation of straight-line ALU code (constant folding); false on unsupported ops.
bool eval_alu(const Inst& in, const uint32_t src[3][4], uint32_t out[4]);
// Freestanding math used by the folder
float fm_sin(float x);
float fm_cos(float x);
float fm_exp2(float x);
float fm_log2(float x);
float fm_pow(float x, float y);
float fm_sqrt(float x);
float fm_floor(float x);

// IR clean-up: constant folding, copy propagation, dead code elimination, temp compaction
void optimize(Module& m);

// Link-time binding of a symbol (per stage)
struct SymLink {
    uint32_t slot = kNone; // uniform vec4 slot, sampler index, attribute location or varying index
    uint32_t samp = kNone; // first sampler index for uniforms containing samplers
    uint32_t size = 0;     // active array size for I/O arrays
    bool packed = false;   // varying sharing slots: slot counts components
    uint8_t comp = 0;      // first component of a uniform packed into a shared slot
    uint16_t cbuf = 0;     // IR constant buffer of a uniform block's first element
    uint8_t index = 0;     // fragment output: source colour 0 or 1
    bool aligned = false;  // packed with layout(component): every element in a slot of its own, from component comp on
};

struct LowerIn {
    const Shader* sh;
    const SymLink* links; // per symbol
    uint32_t cbuf_vec4s;
    const uint8_t* samp_targets; // per sampler index: TexTarget
    uint32_t nsamplers;
    Vec<char>* log;
    uint32_t sampler_lod = kNone; // Program::sampler_lod
    const Vec<Io>* need = nullptr; // outputs the next stage reads, written as zero if the shader leaves them out
    uint32_t scalar_shadow = 0; // out: bit per sampler index read by shadow functions returning float
};

// Lowers main of a linked shader into m (unoptimized); false with log message on failure.
bool lower_shader(LowerIn& in, Module& m);

// The dimension of s that its highest constant index sizes: the one inside the vertex or block array, else the outermost
inline uint32_t sized_dim(const Shader& sh, const Symbol& s) {
    return s.io_block != kNone ? sh.io_blocks[s.io_block].arr.dims() : s.qual == Qual::kGeomIn ? 1 : 0;
}

// Dimension an index applied to node base selects in: the indices between base and the variable under it; kNone
// through anything else
inline uint32_t index_depth(const Shader& sh, uint32_t base) {
    uint32_t d = 0, n = base;
    for (; sh.nodes[n].kind == NK::kIndex; n = sh.nodes[n].a) ++d;
    return sh.nodes[n].kind == NK::kVar ? d : kNone;
}

// Static use analysis from main: sets kSymUsed / kSymWritten / kSymDynIndex / max_index on a copy.
struct Use {
    uint16_t flags = 0;
    int32_t max_index = -1;
};
void collect_uses(const Shader& sh, Vec<Use>& uses, Vec<uint8_t>& fn_used);

Sem out_sem(Bi bi, uint8_t& idx); // semantic of a special variable
TexTarget samp_target(Samp s);
TexRet samp_ret(Base b);
// Spatial coordinates (3 for cube maps), layer and reference of a sampler type
struct SampShape {
    uint8_t dims;
    bool array, shadow;
};
SampShape samp_shape(Samp s);
GlType gl_type(const Type& t);

} // namespace gpu::shader::glsl
