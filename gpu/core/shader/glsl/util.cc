// GLSL compiler shared helpers: identifier pool, diagnostics, type layout queries
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/glsl/internal.h"
#include "common/lock.h"

namespace gpu::shader::glsl {
namespace {

uint32_t hash_str(const char* s, size_t n) {
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < n; ++i) h = (h ^ static_cast<uint8_t>(s[i])) * 16777619u;
    return h;
}

constexpr uint8_t kAvAll = kAvDesktop | kAvEs;

constexpr Type tk(Base b, uint8_t r = 1, uint8_t c = 1) {
    Type t;
    t.base = b, t.rows = r, t.cols = c;
    return t;
}
constexpr Type ts(Samp s, Base ret = Base::kFloat) {
    Type t;
    t.base = Base::kSampler, t.samp = s, t.ret = ret;
    return t;
}
constexpr Type ti(Samp s, Base ret = Base::kFloat) {
    Type t = ts(s, ret);
    t.base = Base::kImage;
    return t;
}
constexpr uint8_t kAvImage = kAvDesktop | kAv130, kAvImageR = kAvImage | kAvReserved;
constexpr uint8_t kAvDesk130 = kAvDesktop | kAv130, kAvDesk140 = kAvDesktop | kAv140;

} // namespace

const TypeKw kTypeKws[] = {
    {"bool", tk(Base::kBool), kAvAll},           {"int", tk(Base::kInt), kAvAll},
    {"float", tk(Base::kFloat), kAvAll},         {"vec2", tk(Base::kFloat, 2), kAvAll},
    {"vec3", tk(Base::kFloat, 3), kAvAll},       {"vec4", tk(Base::kFloat, 4), kAvAll},
    {"ivec2", tk(Base::kInt, 2), kAvAll},        {"ivec3", tk(Base::kInt, 3), kAvAll},
    {"ivec4", tk(Base::kInt, 4), kAvAll},        {"bvec2", tk(Base::kBool, 2), kAvAll},
    {"bvec3", tk(Base::kBool, 3), kAvAll},       {"bvec4", tk(Base::kBool, 4), kAvAll},
    {"mat2", tk(Base::kFloat, 2, 2), kAvAll},    {"mat3", tk(Base::kFloat, 3, 3), kAvAll},
    {"mat4", tk(Base::kFloat, 4, 4), kAvAll},    {"mat2x2", tk(Base::kFloat, 2, 2), kAvDesktop | kAv120},
    {"mat2x3", tk(Base::kFloat, 3, 2), kAvDesktop | kAv120}, {"mat2x4", tk(Base::kFloat, 4, 2), kAvDesktop | kAv120},
    {"mat3x2", tk(Base::kFloat, 2, 3), kAvDesktop | kAv120}, {"mat3x3", tk(Base::kFloat, 3, 3), kAvDesktop | kAv120},
    {"mat3x4", tk(Base::kFloat, 4, 3), kAvDesktop | kAv120}, {"mat4x2", tk(Base::kFloat, 2, 4), kAvDesktop | kAv120},
    {"mat4x3", tk(Base::kFloat, 3, 4), kAvDesktop | kAv120}, {"mat4x4", tk(Base::kFloat, 4, 4), kAvDesktop | kAv120},
    {"sampler1D", ts(Samp::k1D), kAvDesktop},    {"sampler2D", ts(Samp::k2D), kAvAll},
    {"sampler3D", ts(Samp::k3D), kAvDesktop},    {"samplerCube", ts(Samp::kCube), kAvAll},
    {"sampler1DShadow", ts(Samp::k1DShadow), kAvDesktop}, {"sampler2DShadow", ts(Samp::k2DShadow), kAvDesktop},
    {"sampler2DRect", ts(Samp::k2DRect), kAvDesktop}, {"sampler2DRectShadow", ts(Samp::k2DRectShadow), kAvDesktop},
    {"sampler1DArray", ts(Samp::k1DArray), kAvDesktop}, {"sampler2DArray", ts(Samp::k2DArray), kAvDesktop},
    {"sampler1DArrayShadow", ts(Samp::k1DArrayShadow), kAvDesktop}, {"sampler2DArrayShadow", ts(Samp::k2DArrayShadow), kAvDesktop},
    {"uint", tk(Base::kUint), kAvDesk130},       {"uvec2", tk(Base::kUint, 2), kAvDesk130},
    {"uvec3", tk(Base::kUint, 3), kAvDesk130},   {"uvec4", tk(Base::kUint, 4), kAvDesk130},
    {"samplerCubeShadow", ts(Samp::kCubeShadow), kAvDesk130},
    {"isampler1D", ts(Samp::k1D, Base::kInt), kAvDesk130}, {"isampler2D", ts(Samp::k2D, Base::kInt), kAvDesk130},
    {"isampler3D", ts(Samp::k3D, Base::kInt), kAvDesk130}, {"isamplerCube", ts(Samp::kCube, Base::kInt), kAvDesk130},
    {"isampler1DArray", ts(Samp::k1DArray, Base::kInt), kAvDesk130},
    {"isampler2DArray", ts(Samp::k2DArray, Base::kInt), kAvDesk130},
    {"usampler1D", ts(Samp::k1D, Base::kUint), kAvDesk130}, {"usampler2D", ts(Samp::k2D, Base::kUint), kAvDesk130},
    {"usampler3D", ts(Samp::k3D, Base::kUint), kAvDesk130}, {"usamplerCube", ts(Samp::kCube, Base::kUint), kAvDesk130},
    {"usampler1DArray", ts(Samp::k1DArray, Base::kUint), kAvDesk130},
    {"usampler2DArray", ts(Samp::k2DArray, Base::kUint), kAvDesk130},
    {"sampler2DMS", ts(Samp::k2DMS), kAvDesktop}, {"sampler2DMSArray", ts(Samp::k2DMSArray), kAvDesktop},
    {"isampler2DMS", ts(Samp::k2DMS, Base::kInt), kAvDesktop}, {"isampler2DMSArray", ts(Samp::k2DMSArray, Base::kInt), kAvDesktop},
    {"usampler2DMS", ts(Samp::k2DMS, Base::kUint), kAvDesk130}, {"usampler2DMSArray", ts(Samp::k2DMSArray, Base::kUint), kAvDesk130},
    {"samplerCubeArray", ts(Samp::kCubeArray), kAvDesktop}, {"samplerCubeArrayShadow", ts(Samp::kCubeArrayShadow), kAvDesktop},
    {"isamplerCubeArray", ts(Samp::kCubeArray, Base::kInt), kAvDesk130},
    {"usamplerCubeArray", ts(Samp::kCubeArray, Base::kUint), kAvDesk130},
    {"samplerBuffer", ts(Samp::kBuffer), kAvDesk140}, {"isamplerBuffer", ts(Samp::kBuffer, Base::kInt), kAvDesk140},
    {"usamplerBuffer", ts(Samp::kBuffer, Base::kUint), kAvDesk140},
    {"isampler2DRect", ts(Samp::k2DRect, Base::kInt), kAvDesk140}, {"usampler2DRect", ts(Samp::k2DRect, Base::kUint), kAvDesk140},
    {"atomic_uint", tk(Base::kAtomic), kAvDesktop},
#define IMAGES(x, b)                                                                                                   \
    {x "image1D", ti(Samp::k1D, b), kAvImageR}, {x "image2D", ti(Samp::k2D, b), kAvImageR},                            \
    {x "image3D", ti(Samp::k3D, b), kAvImageR}, {x "imageCube", ti(Samp::kCube, b), kAvImageR},                        \
    {x "image1DArray", ti(Samp::k1DArray, b), kAvImageR}, {x "image2DArray", ti(Samp::k2DArray, b), kAvImageR},        \
    {x "imageBuffer", ti(Samp::kBuffer, b), kAvImageR}, {x "image2DRect", ti(Samp::k2DRect, b), kAvImage},             \
    {x "imageCubeArray", ti(Samp::kCubeArray, b), kAvImage}, {x "image2DMS", ti(Samp::k2DMS, b), kAvImage},            \
    {x "image2DMSArray", ti(Samp::k2DMSArray, b), kAvImage},
    IMAGES("", Base::kFloat) IMAGES("i", Base::kInt) IMAGES("u", Base::kUint)
#undef IMAGES
};
const uint32_t kNumTypeKws = sizeof(kTypeKws) / sizeof(kTypeKws[0]);

uint32_t Names::intern(const char* s, size_t n) {
    const uint32_t f = find(s, n);
    if (f != kNoSlot) return f;
    if (off.size() * 2 >= hash.size()) {
        const size_t cap = hash.size() ? hash.size() * 2 : 256;
        if (!hash.resize(cap)) return kNoSlot;
        for (uint32_t& h : hash) h = kNoSlot;
        for (uint32_t id = 0; id < off.size(); ++id) {
            const char* p = pool.data() + off[id];
            size_t len = 0;
            while (p[len]) ++len;
            uint32_t b = hash_str(p, len) & (cap - 1);
            while (hash[b] != kNoSlot) b = (b + 1) & (cap - 1);
            hash[b] = id;
        }
    }
    const uint32_t id = static_cast<uint32_t>(off.size());
    if (!off.push(static_cast<uint32_t>(pool.size())) || !pool.append(s, n) || !pool.push(0)) return kNoSlot;
    uint32_t b = hash_str(s, n) & (hash.size() - 1);
    while (hash[b] != kNoSlot) b = (b + 1) & (hash.size() - 1);
    hash[b] = id;
    return id;
}

uint32_t Names::find(const char* s, size_t n) const {
    if (hash.empty()) return kNoSlot;
    uint32_t b = hash_str(s, n) & (hash.size() - 1);
    while (hash[b] != kNoSlot) {
        if (str_eqn(s, n, pool.data() + off[hash[b]])) return hash[b];
        b = (b + 1) & (hash.size() - 1);
    }
    return kNoSlot;
}

Str& Str::operator<<(uint32_t n) {
    char b[10];
    int k = 0;
    do b[k++] = static_cast<char>('0' + n % 10); while (n /= 10);
    while (k) v.push(b[--k]);
    return *this;
}

Str& Str::operator<<(int32_t n) {
    if (n < 0) v.push('-');
    return *this << (n < 0 ? 0u - static_cast<uint32_t>(n) : static_cast<uint32_t>(n));
}

void log_str(Vec<char>& log, const char* s) {
    if (!log.empty() && !log.back()) log.pop();
    while (*s) log.push(*s++);
    log.push(0);
}

void diag(Vec<char>& log, bool error, uint32_t file, uint32_t line, uint32_t col, const char* msg) {
    Str s;
    s << file << ':' << line << '(' << col << "): " << (error ? "error: " : "warning: ") << msg << '\n';
    log_str(log, s.c_str());
}

// Process-wide: types are compared across the shaders a program links; the lists stay as few as the distinct
// dimension lists compiled
const int32_t* intern_dims(const int32_t* d, uint32_t n) {
    static constinit Vec<int32_t*> pool;
    static constinit usr::Lock lock;
    int32_t* e = nullptr;
    usr::Session::outside([&] {
        usr::Guard g(lock);
        for (int32_t* p : pool) {
            bool same = static_cast<uint32_t>(p[0]) == n;
            for (uint32_t i = 0; i < n && same; ++i) same = p[1 + i] == d[i];
            if (same) return void(e = p);
        }
        if (pool.reserve(pool.size() + 1)) e = static_cast<int32_t*>(usr::malloc((n + 1) * sizeof(int32_t)));
        if (!e) return;
        e[0] = static_cast<int32_t>(n);
        for (uint32_t i = 0; i < n; ++i) e[1 + i] = d[i];
        pool.push(e);
    });
    if (!e) return usr::Session::give_up(), nullptr;
    return e + 1;
}

const Member& member(const Shader& sh, const Type& t, uint32_t i) { return sh.members[sh.structs[t.strct].first + i]; }

void type_str(const Shader& sh, const Type& t, Str& out) {
    const Type e = t.base_elem();
    if (e.base == Base::kError) out << "<error>";
    else if (e.base == Base::kVoid) out << "void";
    else if (e.base == Base::kStruct) out << sh.names.str(sh.structs[e.strct].name);
    else
        for (uint32_t i = 0; i < kNumTypeKws; ++i)
            if (kTypeKws[i].type == e) {
                out << kTypeKws[i].name;
                break;
            }
    for (Type a = t; a.arr(); a = a.elem()) {
        if (a.length() > 0) out << '[' << static_cast<uint32_t>(a.length()) << ']';
        else out << "[]";
    }
}

uint32_t slots(const Shader& sh, const Type& t) {
    uint32_t n = 0;
    if (t.base == Base::kStruct) {
        const Struct& s = sh.structs[t.strct];
        for (uint32_t i = 0; i < s.count; ++i) n += slots(sh, sh.members[s.first + i].type);
    } else if (t.basic()) {
        n = t.cols;
    }
    return n * t.count();
}

bool has_base(const Shader& sh, const Type& t, Base b) {
    if (t.base != Base::kStruct) return t.base == b;
    const Struct& s = sh.structs[t.strct];
    for (uint32_t i = 0; i < s.count; ++i)
        if (has_base(sh, sh.members[s.first + i].type, b)) return true;
    return false;
}

Std140 std140(const Shader& sh, const Type& t, bool rowm, bool tight) {
    Std140 l;
    if (t.base == Base::kStruct) {
        const Struct& s = sh.structs[t.strct];
        l.align = tight ? 4 : 16, l.size = std140_offset(sh, s, s.count, rowm, tight);
        for (uint32_t i = 0; i < s.count; ++i) {
            const Member& m = sh.members[s.first + i];
            if (const uint32_t a = std140(sh, m.type, rowm || m.row_major, tight).align; a > l.align) l.align = a;
        }
    } else if (t.cols > 1) {
        l.align = std140_matrix(t, rowm, tight), l.size = l.align * (rowm ? t.rows : t.cols);
    } else {
        l.align = t.rows == 1 ? 4 : t.rows == 2 ? 8 : 16, l.size = 4u * t.rows;
    }
    if (t.arr()) {
        if (!tight) l.align = 16;
        l.stride = (l.size + l.align - 1) & ~(l.align - 1);
        l.size = l.stride * t.count();
    }
    return l;
}

uint32_t std140_stride(const Shader& sh, const Type& t, bool rowm, bool tight) {
    return t.dims() > 1 ? std140(sh, t.elem(), rowm, tight).size : std140(sh, t, rowm, tight).stride;
}

// Offset of a member; for member == s.count the size of the structure
uint32_t std140_offset(const Shader& sh, const Struct& s, uint32_t member, bool rowm, bool tight) {
    uint32_t off = 0, max = tight ? 4 : 16;
    for (uint32_t i = 0; i < s.count; ++i) {
        const Member& m = sh.members[s.first + i];
        const Std140 l = std140(sh, m.type, rowm || m.row_major, tight);
        if (l.align > max) max = l.align;
        off = (off + l.align - 1) & ~(l.align - 1);
        if (m.offset != kNone) off = m.offset;
        if (i == member) return off;
        off += l.size;
    }
    return (off + max - 1) & ~(max - 1);
}

uint32_t samplers(const Shader& sh, const Type& t) {
    uint32_t n = 0;
    if (t.base == Base::kStruct) {
        const Struct& s = sh.structs[t.strct];
        for (uint32_t i = 0; i < s.count; ++i) n += samplers(sh, sh.members[s.first + i].type);
    } else if (t.base == Base::kSampler || t.base == Base::kImage) {
        n = 1;
    }
    return n * t.count();
}

uint32_t comps(const Shader& sh, const Type& t) {
    uint32_t n = 0;
    if (t.base == Base::kStruct) {
        const Struct& s = sh.structs[t.strct];
        for (uint32_t i = 0; i < s.count; ++i) n += comps(sh, sh.members[s.first + i].type);
    } else if (t.basic()) {
        n = t.rows * t.cols;
    }
    return n * t.count();
}

const char* opaque_name(const Type& t) { return t.base == Base::kImage ? "image" : t.base == Base::kAtomic ? "atomic counter" : "sampler"; }

bool has_sampler(const Shader& sh, const Type& t) {
    if (t.base == Base::kSampler || t.base == Base::kImage || t.base == Base::kAtomic) return true;
    if (t.base != Base::kStruct) return false;
    const Struct& s = sh.structs[t.strct];
    for (uint32_t i = 0; i < s.count; ++i)
        if (has_sampler(sh, sh.members[s.first + i].type)) return true;
    return false;
}

bool same_struct_types(const Shader& a, const Type& ta, const Shader& b, const Type& tb, bool located) {
    if (ta.base != tb.base || !ta.same_dims(tb)) return false;
    if (ta.base != Base::kStruct) return ta == tb;
    const Struct& sa = a.structs[ta.strct];
    const Struct& sb = b.structs[tb.strct];
    if (sa.count != sb.count || (!located && !str_eq(a.names.str(sa.name), b.names.str(sb.name)))) return false;
    for (uint32_t i = 0; i < sa.count; ++i) {
        const Member& ma = a.members[sa.first + i];
        const Member& mb = b.members[sb.first + i];
        if (!str_eq(a.names.str(ma.name), b.names.str(mb.name)) || ma.row_major != mb.row_major || ma.offset != mb.offset || ma.align != mb.align ||
            !same_struct_types(a, ma.type, b, mb.type, located))
            return false;
    }
    return true;
}

namespace {
void slot_walk(const Shader& sh, const Type& t, uint32_t& comp, Vec<SlotDesc>& out) {
    const uint32_t n = t.count();
    for (uint32_t e = 0; e < n; ++e) {
        if (t.base == Base::kStruct) {
            const Struct& s = sh.structs[t.strct];
            for (uint32_t i = 0; i < s.count; ++i) slot_walk(sh, sh.members[s.first + i].type, comp, out);
        } else if (t.basic()) {
            for (uint32_t c = 0; c < t.cols; ++c) {
                out.push({comp, t.rows, t.base});
                comp += t.rows;
            }
        }
    }
}
} // namespace

void slot_list(const Shader& sh, const Type& t, Vec<SlotDesc>& out) {
    out.clear();
    uint32_t comp = 0;
    slot_walk(sh, t, comp, out);
}

TexTarget samp_target(Samp s) {
    switch (s) {
    case Samp::k1D: return TexTarget::k1D;
    case Samp::kBuffer: return TexTarget::kBuffer;
    case Samp::k3D: return TexTarget::k3D;
    case Samp::kCube: return TexTarget::kCube;
    case Samp::kCubeShadow: return TexTarget::kShadowCube;
    case Samp::kCubeArray: return TexTarget::kCubeArray;
    case Samp::kCubeArrayShadow: return TexTarget::kShadowCubeArray;
    case Samp::k1DShadow: return TexTarget::kShadow1D;
    case Samp::k2DShadow: return TexTarget::kShadow2D;
    case Samp::k2DRect: return TexTarget::kRect;
    case Samp::k2DRectShadow: return TexTarget::kShadowRect;
    case Samp::k1DArray: return TexTarget::k1DArray;
    case Samp::k2DArray: return TexTarget::k2DArray;
    case Samp::k1DArrayShadow: return TexTarget::kShadow1DArray;
    case Samp::k2DArrayShadow: return TexTarget::kShadow2DArray;
    case Samp::k2DMS: return TexTarget::k2DMS;
    case Samp::k2DMSArray: return TexTarget::k2DMSArray;
    default: return TexTarget::k2D;
    }
}

// Faces of cube maps are layers
TexTarget image_target(Samp s) {
    switch (s) {
    case Samp::kCube: case Samp::kCubeArray: case Samp::k2DMSArray: return TexTarget::k2DArray;
    case Samp::k2DRect: case Samp::k2DMS: return TexTarget::k2D;
    default: return samp_target(s);
    }
}

uint8_t image_coords(Samp s) {
    switch (s) {
    case Samp::k1D: case Samp::kBuffer: return 1;
    case Samp::k2D: case Samp::k2DRect: case Samp::k1DArray: case Samp::k2DMS: return 2;
    default: return 3;
    }
}

TexRet samp_ret(Base b) { return b == Base::kInt ? TexRet::kInt : b == Base::kUint ? TexRet::kUint : TexRet::kFloat; }

SampShape samp_shape(Samp s) {
    switch (s) {
    case Samp::k1D: case Samp::kBuffer: return {1, false, false};
    case Samp::k3D: case Samp::kCube: return {3, false, false};
    case Samp::k1DShadow: return {1, false, true};
    case Samp::k2DShadow: case Samp::k2DRectShadow: return {2, false, true};
    case Samp::kCubeShadow: return {3, false, true};
    case Samp::kCubeArray: return {3, true, false};
    case Samp::kCubeArrayShadow: return {3, true, true};
    case Samp::k1DArray: return {1, true, false};
    case Samp::k2DArray: case Samp::k2DMSArray: return {2, true, false};
    case Samp::k1DArrayShadow: return {1, true, true};
    case Samp::k2DArrayShadow: return {2, true, true};
    default: return {2, false, false};
    }
}

GlType gl_type(const Type& t) {
    if (t.base == Base::kAtomic) return GlType::kAtomicCounter;
    if (t.base == Base::kImage) {
        // Order of the GL_IMAGE_* enums, which the integer ones repeat
        constexpr Samp kOrder[] = {Samp::k1D, Samp::k2D, Samp::k3D, Samp::k2DRect, Samp::kCube, Samp::kBuffer,
                                   Samp::k1DArray, Samp::k2DArray, Samp::kCubeArray, Samp::k2DMS, Samp::k2DMSArray};
        uint32_t k = 0;
        while (kOrder[k] != t.samp) ++k;
        return static_cast<GlType>(static_cast<uint32_t>(GlType::kImage1D) + k + (t.ret == Base::kInt ? 11u : t.ret == Base::kUint ? 22u : 0u));
    }
    if (t.base == Base::kSampler && t.ret != Base::kFloat) {
        // Shadow samplers have no integer variants
        constexpr GlType i[] = {GlType::kISampler1D, GlType::kISampler2D, GlType::kISampler3D, GlType::kISamplerCube,
                                GlType::kISampler1DArray, GlType::kISampler2DArray, GlType::kISampler2DMS, GlType::kISampler2DMSArray,
                                GlType::kISamplerBuffer, GlType::kISampler2DRect, GlType::kISamplerCubeArray};
        constexpr GlType u[] = {GlType::kUSampler1D, GlType::kUSampler2D, GlType::kUSampler3D, GlType::kUSamplerCube,
                                GlType::kUSampler1DArray, GlType::kUSampler2DArray, GlType::kUSampler2DMS, GlType::kUSampler2DMSArray,
                                GlType::kUSamplerBuffer, GlType::kUSampler2DRect, GlType::kUSamplerCubeArray};
        const uint32_t s = static_cast<uint32_t>(t.samp);
        const uint32_t k = t.samp == Samp::k1DArray ? 4 : t.samp == Samp::k2DArray ? 5 : t.samp == Samp::k2DMS ? 6
                           : t.samp == Samp::k2DMSArray ? 7 : t.samp == Samp::kBuffer ? 8 : t.samp == Samp::k2DRect ? 9
                           : t.samp == Samp::kCubeArray ? 10 : s < 4 ? s : 11;
        return k > 10 ? GlType::kNone : t.ret == Base::kInt ? i[k] : u[k];
    }
    if (t.base == Base::kSampler) {
        constexpr GlType k[] = {GlType::kSampler1D,       GlType::kSampler2D,       GlType::kSampler3D,
                                GlType::kSamplerCube,     GlType::kSampler1DShadow, GlType::kSampler2DShadow,
                                GlType::kSampler2DRect,   GlType::kSampler2DRectShadow,
                                GlType::kSamplerCubeShadow,
                                GlType::kSampler1DArray,  GlType::kSampler2DArray,
                                GlType::kSampler1DArrayShadow, GlType::kSampler2DArrayShadow,
                                GlType::kSampler2DMS,     GlType::kSampler2DMSArray, GlType::kSamplerBuffer,
                                GlType::kSamplerCubeArray, GlType::kSamplerCubeArrayShadow};
        return k[static_cast<uint8_t>(t.samp)];
    }
    if (t.cols > 1) {
        constexpr GlType k[3][3] = {{GlType::kMat2, GlType::kMat2x3, GlType::kMat2x4},
                                    {GlType::kMat3x2, GlType::kMat3, GlType::kMat3x4},
                                    {GlType::kMat4x2, GlType::kMat4x3, GlType::kMat4}};
        return k[t.cols - 2][t.rows - 2];
    }
    constexpr GlType f[] = {GlType::kFloat, GlType::kVec2, GlType::kVec3, GlType::kVec4};
    constexpr GlType i[] = {GlType::kInt, GlType::kIVec2, GlType::kIVec3, GlType::kIVec4};
    constexpr GlType u[] = {GlType::kUint, GlType::kUVec2, GlType::kUVec3, GlType::kUVec4};
    constexpr GlType b[] = {GlType::kBool, GlType::kBVec2, GlType::kBVec3, GlType::kBVec4};
    if (t.base == Base::kFloat) return f[t.rows - 1];
    if (t.base == Base::kInt) return i[t.rows - 1];
    if (t.base == Base::kUint) return u[t.rows - 1];
    if (t.base == Base::kBool) return b[t.rows - 1];
    return GlType::kNone;
}

} // namespace gpu::shader::glsl
