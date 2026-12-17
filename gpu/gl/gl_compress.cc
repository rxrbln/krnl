// S3TC, RGTC, BPTC, ETC2 and EAC compressed textures (GL 2.1 section 3.8.3, EXT_texture_compression_s3tc,
// ARB_texture_compression_rgtc, ARB_texture_compression_bptc, ARB_ES3_compatibility)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Every compressed image keeps its blocks in client memory: they are what queries return, sub-images modify and
// re-created pipe textures load. The pipe samples the blocks, or decoded texels where it lacks the formats.

#include "gl/gl_int.h"
#include "core/util/bc.h"
#include "core/util/sw_fmt.h"

namespace glint {

namespace {

using abi::PipeFmt;

float clamp01(float v) { return v > 0.0f ? (v < 1.0f ? v : 1.0f) : 0.0f; }

// Formats of GL_COMPRESSED_TEXTURE_FORMATS: general purpose ones, so not DXT1 with its one-bit alpha
constexpr GLenum kQueryFormats[] = {GL_COMPRESSED_RGB_S3TC_DXT1_EXT, GL_COMPRESSED_RGBA_S3TC_DXT3_EXT,
                                    GL_COMPRESSED_RGBA_S3TC_DXT5_EXT};

uint32_t blocks(uint32_t texels) { return (texels + 3u) / 4u; }
uint64_t comp_bytes(PipeFmt f, uint32_t w, uint32_t h, uint32_t d) { return uint64_t{blocks(w)} * blocks(h) * d * gpu::bc::block_bytes(f); }

GlCompImage* find(uint32_t serial, uint32_t level, uint32_t face) {
    DynArray<GlCompImage>& v = ctx().comp_images;
    for (size_t i = 0; i < v.count; ++i)
        if (v[i].serial == serial && v[i].level == level && v[i].face == face) return &v[i];
    return nullptr;
}

// Memory for blocks, counting the images that use it
constexpr size_t kMemHead = 16u;
uint32_t& mem_users(uint8_t* mem) { return *reinterpret_cast<uint32_t*>(mem - kMemHead); }
uint8_t* mem_new(size_t bytes) {
    auto* p = static_cast<uint8_t*>(usr::malloc(kMemHead + bytes));
    if (!p) return nullptr;
    return mem_users(p + kMemHead) = 1u, p + kMemHead;
}
void mem_drop(uint8_t* mem) {
    if (mem && !--mem_users(mem)) usr::free(mem - kMemHead);
}

void remove(GlCompImage& im) {
    DynArray<GlCompImage>& v = ctx().comp_images;
    mem_drop(im.mem);
    im = v[v.count - 1u];
    --v.count;
}

// Words of an uncompressed texel: A8R8G8B8, or for BC6H and EAC four half floats R, G, B, A
uint32_t texel_words(PipeFmt f) { return gpu::bc::is_wide(f) ? 2u : 1u; }

// Blocks covering the w x h texel rectangle at (x, y) of im, from a tight image of that size. Blocks reaching over
// the image edge repeat the edge texels.
void encode(GlCompImage& im, uint32_t x, uint32_t y, uint32_t w, uint32_t h, const uint32_t* px) {
    const uint32_t bb = gpu::bc::block_bytes(im.fmt), stride = blocks(im.w) * bb;
    const bool flt = gpu::bc::is_wide(im.fmt);
    const bool punch = im.ifmt == GL_COMPRESSED_RGBA_S3TC_DXT1_EXT || im.ifmt == GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT1_EXT;
    for (uint32_t by = 0; by < blocks(h); ++by)
        for (uint32_t bx = 0; bx < blocks(w); ++bx) {
            uint8_t t[64], *const out = im.blocks + size_t{y / 4u + by} * stride + size_t{x / 4u + bx} * bb;
            uint16_t hf[48];
            for (uint32_t i = 0; i < 16u; ++i) {
                const uint32_t tx = bx * 4u + i % 4u, ty = by * 4u + i / 4u;
                const size_t at = size_t{ty < h ? ty : h - 1u} * w + (tx < w ? tx : w - 1u);
                if (flt) {
                    for (uint32_t c = 0; c < 3u; ++c) hf[3u * i + c] = reinterpret_cast<const uint16_t*>(px)[4u * at + c];
                    continue;
                }
                const uint32_t p = px[at];
                t[4u * i] = static_cast<uint8_t>(p >> 16), t[4u * i + 1u] = static_cast<uint8_t>(p >> 8);
                t[4u * i + 2u] = static_cast<uint8_t>(p), t[4u * i + 3u] = static_cast<uint8_t>(p >> 24);
            }
            if (flt) gpu::bc::encode_float(im.fmt, hf, out);
            else gpu::bc::encode(im.fmt, t, punch, out);
        }
}

// Image z of client images to tight texels of the base format, with the unpack state
bool unpack(GLenum ifmt, uint32_t k, uint32_t w, uint32_t h, uint32_t z, GLenum format, GLenum type, const void* pixels, DynArray<uint32_t>& out) {
    const GlContext& g = ctx();
    const PipeFmt fmt = comp_fmt(static_cast<GLint>(ifmt));
    if (!out.resize(size_t{w} * h * texel_words(fmt))) return set_err(GL_OUT_OF_MEMORY), false;
    const size_t bpp = px_bytes(format, type), row_px = g.unpack_row_len ? g.unpack_row_len : w;
    const size_t align = g.unpack_align ? g.unpack_align : 1u, stride = (row_px * bpp + align - 1u) & ~(align - 1u);
    const size_t img = !tgt_depth_layers(k) && k != kTgt3D ? 0u : (g.unpack_img_height ? g.unpack_img_height : h) * (size_t{g.unpack_skip_imgs} + z);
    const auto* src = static_cast<const uint8_t*>(pixels) + (img + g.unpack_skip_rows) * stride + g.unpack_skip_px * bpp;
    const GLenum base = base_internal_format(static_cast<GLint>(ifmt));
    if (gpu::bc::is_wide(fmt)) {
        auto* o = reinterpret_cast<uint16_t*>(out.data);
        for (uint32_t y = 0; y < h; ++y)
            for (uint32_t x = 0; x < w; ++x, o += 4) {
                float v[4];
                px_unpack(format, type, src + y * stride + x * bpp, v);
                for (int c = 0; c < 4; ++c) o[c] = gpu::sw::f2h(v[c]);
            }
        return true;
    }
    if (gpu::bc::is_signed(fmt)) {
        auto snorm = [](float v) {
            v = v > 1.0f ? 1.0f : v > -1.0f ? v : -1.0f;
            return static_cast<uint32_t>(v * 127.0f + 128.5f);
        };
        for (uint32_t y = 0; y < h; ++y)
            for (uint32_t x = 0; x < w; ++x) {
                float v[4];
                px_unpack(format, type, src + y * stride + x * bpp, v);
                out[size_t{y} * w + x] = 0xff000080u | snorm(v[0]) << 16 | snorm(base == GL_RG ? v[1] : 0.0f) << 8;
            }
        return true;
    }
    for (uint32_t y = 0; y < h; ++y) px_texels(format, type, src + y * stride, w, base, false, out.data + size_t{y} * w);
    return true;
}

// Takes over blocks as the image of (level, face)
void define(GlTexture& t, uint32_t k, uint32_t level, uint32_t face, GLenum ifmt, uint32_t w, uint32_t h, uint32_t d,
            uint8_t* blk) {
    GlContext& g = ctx();
    flush_tris();
    tex_resolve(t);
    if (level == 0u) {
        t.base_fmt = base_internal_format(static_cast<GLint>(ifmt)), t.ifmt = ifmt;
        if (face < kCubeFaces) t.face_ifmt[face] = ifmt;
        if (k == kTgt2D && old_3d(g) && !tex_gem_alloc(t, w, h, 0u)) return mem_drop(blk);
    }
    if (face < kCubeFaces) t.face_defined[face] &= ~(1u << level), cube_update(t);
    else t.pipe_defined &= ~(1u << level);
    if (level == 0u)
        glsl_tex_image(t, 0u, 0u, 0u, w, h, w, GL_BGRA, GL_UNSIGNED_BYTE, nullptr, true, false, face < kCubeFaces ? face : 0u, d);
    comp_drop(t.serial, level, face);
    const size_t n = g.comp_images.count;
    if (!g.comp_images.resize(n + 1u)) return mem_drop(blk), set_err(GL_OUT_OF_MEMORY);
    g.comp_images[n] = GlCompImage{t.serial, level, face, w, h, d, ifmt, comp_fmt(static_cast<GLint>(ifmt)), blk, 0u, blk};
    glsl_comp_load(t, g.comp_images[n]);
    if (level == 0u) t.pipe_stale = 0u;
}

// Biased signed texels to unsigned ones, negative values become 0
void comp_clamp(DynArray<uint32_t>& px) {
    auto u8 = [](uint32_t v) { return v > 128u ? ((v - 128u) * 510u + 127u) / 254u : 0u; };
    for (size_t i = 0; i < px.count; ++i) {
        const uint32_t p = px[i];
        px[i] = (p & 0xff000000u) | u8(p >> 16 & 0xffu) << 16 | u8(p >> 8 & 0xffu) << 8 | u8(p & 0xffu);
    }
}

// After images changed: the plain BO of the triangle commands, automatic mipmaps, dependent state
void changed(GlTexture& t, uint32_t k, uint32_t level, uint32_t face) {
    GlContext& g = ctx();
    state_changed(kSgTexObj);
    if (k == kTgt2D && t.gem_handle) {
        const GlCompImage* im = comp_find(t, level, face);
        DynArray<uint32_t> px{};
        if (im && comp_decode(*im, 0u, 0u, im->w, im->h, px)) {
            if (gpu::bc::is_signed(im->fmt) && !gpu::bc::is_wide(im->fmt)) comp_clamp(px);
            with_packed_transfer([&] { tex_gem_write(t, level, 0u, 0u, im->w, im->h, GL_BGRA, GL_UNSIGNED_BYTE, px.data); });
        }
        px.release();
        if (level) t.has_mips = true;
    }
    if (level == 0u && t.auto_mips) tex_gen_mips(t);
    g.state_dirty = true;
    tex_changed(t);
}

GlTexture* bound(uint32_t k) {
    GlContext& g = ctx();
    GlTexture* t = ensure_tex(g, g.tex_units[g.active_tex_unit].bound[k]);
    if (!t) set_err(GL_OUT_OF_MEMORY);
    return t;
}

// 2D, cube map face and 2D array targets hold compressed images, 3D ones BPTC only; kTgtCount for others
uint32_t comp_target(GLenum target, GLenum ifmt, bool sliced, uint32_t& face) {
    face = cube_face(target);
    if (const uint32_t k = tex_tgt(target); sliced) return comp_sliced(k, static_cast<GLint>(ifmt)) && tgt_ok(k) ? k : kTgtCount;
    return face < kCubeFaces ? kTgtCube : target == GL_TEXTURE_2D ? kTgt2D : kTgtCount;
}

// Offsets on block boundaries, sizes of whole blocks or up to the image edge
bool block_rect(const GlCompImage& im, GLint x, GLint y, GLsizei w, GLsizei h) {
    if (x < 0 || y < 0 || w < 0 || h < 0 || int64_t{x} + w > im.w || int64_t{y} + h > im.h)
        return set_err(GL_INVALID_VALUE), false;
    if ((x & 3) || (y & 3) || ((w & 3) && x + w != static_cast<GLint>(im.w)) || ((h & 3) && y + h != static_cast<GLint>(im.h)))
        return set_err(GL_INVALID_OPERATION), false;
    return true;
}

} // namespace

bool s3tc_ok() { return has_glsl(ctx()) || (hw_fixed(ctx()) && (ctx().pipe_caps.features & abi::kPipeFeatTexCompressed)); }
// Pipes without BPTC get it decoded at upload, as Mesa's state tracker does, here into RGBA8 and RGBA16F
static bool bptc_native() { return ctx().pipe_caps.features2 & abi::kPipeFeat2TexBptc; }
bool bptc_ok() { return ctx().glsl && integer_ok() && (bptc_native() || (ctx().pipe_caps.features & abi::kPipeFeatTexFloat)); }

// The same for ETC2; half floats hold the 11 bits of EAC
static bool etc2_native() { return ctx().pipe_caps.features2 & abi::kPipeFeat2TexEtc2; }
bool etc2_ok() { return ctx().glsl && integer_ok() && (etc2_native() || (ctx().pipe_caps.features & abi::kPipeFeatTexFloat)); }

PipeFmt comp_store_fmt(PipeFmt f) {
    if (gpu::bc::is_etc2(f)) return etc2_native() ? f : gpu::bc::is_eac(f) ? PipeFmt::kR16G16B16A16Float : gpu::bc::linear_fmt(f) != f ? kSrgbFmt : kColorFmt;
    if (f < PipeFmt::kBc4Unorm) return f != PipeFmt::kNone && (ctx().pipe_caps.features & abi::kPipeFeatTexCompressed) ? f : PipeFmt::kNone;
    if (f < PipeFmt::kBc6hUfloat || bptc_native()) return f;
    return gpu::bc::is_wide(f) ? PipeFmt::kR16G16B16A16Float : f == PipeFmt::kBc7Srgb ? kSrgbFmt : kColorFmt;
}
bool comp_sliced(uint32_t k, GLint ifmt) { return tgt_depth_layers(k) || (k == kTgt3D && comp_fmt(ifmt) >= PipeFmt::kBc6hUfloat && !gpu::bc::is_etc2(comp_fmt(ifmt))); }

bool rgtc_ok() { return ctx().glsl && (ctx().pipe_caps.features & abi::kPipeFeatTexRgtc); }

abi::PipeFmt comp_fmt(GLint ifmt) {
    if (!s3tc_ok()) return PipeFmt::kNone;
    switch (ifmt) {
    case GL_COMPRESSED_RED_RGTC1: return rgtc_ok() ? PipeFmt::kBc4Unorm : PipeFmt::kNone;
    case GL_COMPRESSED_SIGNED_RED_RGTC1: return rgtc_ok() ? PipeFmt::kBc4Snorm : PipeFmt::kNone;
    case GL_COMPRESSED_RG_RGTC2: return rgtc_ok() ? PipeFmt::kBc5Unorm : PipeFmt::kNone;
    case GL_COMPRESSED_SIGNED_RG_RGTC2: return rgtc_ok() ? PipeFmt::kBc5Snorm : PipeFmt::kNone;
    case GL_COMPRESSED_RGBA_BPTC_UNORM: return bptc_ok() ? PipeFmt::kBc7Unorm : PipeFmt::kNone;
    case GL_COMPRESSED_SRGB_ALPHA_BPTC_UNORM: return !bptc_ok() ? PipeFmt::kNone : srgb_ok() ? PipeFmt::kBc7Srgb : PipeFmt::kBc7Unorm;
    case GL_COMPRESSED_RGB_BPTC_SIGNED_FLOAT: return bptc_ok() ? PipeFmt::kBc6hSfloat : PipeFmt::kNone;
    case GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT: return bptc_ok() ? PipeFmt::kBc6hUfloat : PipeFmt::kNone;
    case GL_COMPRESSED_RGB8_ETC2: case GL_COMPRESSED_SRGB8_ETC2: case GL_COMPRESSED_RGB8_PUNCHTHROUGH_ALPHA1_ETC2:
    case GL_COMPRESSED_SRGB8_PUNCHTHROUGH_ALPHA1_ETC2: case GL_COMPRESSED_RGBA8_ETC2_EAC: case GL_COMPRESSED_SRGB8_ALPHA8_ETC2_EAC: {
        if (!etc2_ok()) return PipeFmt::kNone;
        const PipeFmt f = static_cast<PipeFmt>(static_cast<uint32_t>(PipeFmt::kEtc2Rgb8Unorm) + (static_cast<GLenum>(ifmt) - GL_COMPRESSED_RGB8_ETC2));
        return srgb_ok() ? f : gpu::bc::linear_fmt(f);
    }
    case GL_COMPRESSED_R11_EAC: return etc2_ok() ? PipeFmt::kEacR11Unorm : PipeFmt::kNone;
    case GL_COMPRESSED_SIGNED_R11_EAC: return etc2_ok() ? PipeFmt::kEacR11Snorm : PipeFmt::kNone;
    case GL_COMPRESSED_RG11_EAC: return etc2_ok() ? PipeFmt::kEacRg11Unorm : PipeFmt::kNone;
    case GL_COMPRESSED_SIGNED_RG11_EAC: return etc2_ok() ? PipeFmt::kEacRg11Snorm : PipeFmt::kNone;
    case GL_COMPRESSED_RGB_S3TC_DXT1_EXT: case GL_COMPRESSED_RGBA_S3TC_DXT1_EXT: return PipeFmt::kBc1Unorm;
    case GL_COMPRESSED_RGBA_S3TC_DXT3_EXT: return PipeFmt::kBc2Unorm;
    case GL_COMPRESSED_RGBA_S3TC_DXT5_EXT: return PipeFmt::kBc3Unorm;
    case GL_COMPRESSED_SRGB_S3TC_DXT1_EXT: case GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT1_EXT: return srgb_ok() ? PipeFmt::kBc1Srgb : PipeFmt::kBc1Unorm;
    case GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT3_EXT: return srgb_ok() ? PipeFmt::kBc2Srgb : PipeFmt::kBc2Unorm;
    case GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT5_EXT: return srgb_ok() ? PipeFmt::kBc3Srgb : PipeFmt::kBc3Unorm;
    default: return PipeFmt::kNone;
    }
}

uint32_t comp_query_formats(GLint* out) {
    if (!s3tc_ok()) return 0u;
    uint32_t n = 0;
    for (GLenum f : kQueryFormats) {
        if (out) out[n] = static_cast<GLint>(f);
        ++n;
    }
    return n;
}

bool block_store_ok(bool pack, bool sliced) {
    const GlContext& g = ctx();
    const uint32_t* n = pack ? g.pack_block : g.unpack_block;
    const uint32_t skip[3] = {pack ? g.pack_skip_px : g.unpack_skip_px, pack ? g.pack_skip_rows : g.unpack_skip_rows, pack ? g.pack_skip_imgs : g.unpack_skip_imgs};
    for (uint32_t i = 0; n[3] && i < (sliced ? 3u : 2u); ++i)
        if (n[i] && skip[i] % n[i]) return set_err(GL_INVALID_OPERATION), false;
    return true;
}

BlockStore block_store(bool pack, bool sliced, PipeFmt f, uint32_t w, uint32_t h, uint32_t d) {
    const GlContext& g = ctx();
    const uint32_t* n = pack ? g.pack_block : g.unpack_block;
    const uint32_t row_len = pack ? g.pack_row_len : g.unpack_row_len, img_h = pack ? g.pack_img_height : g.unpack_img_height;
    auto units = [](uint32_t v, uint32_t unit) { return (v + unit - 1u) / unit; };
    bool large = false; // past any memory
    auto keep = [&](uint64_t v) { return v >> 32 ? large = true, uint64_t{0} : v; };
    const uint64_t line = uint64_t{blocks(w)} * gpu::bc::block_bytes(f);
    BlockStore s{0u, line, 0u, 0u};
    if (n[3] && n[0]) {
        if (row_len) s.row = keep(uint64_t{units(row_len, n[0])} * n[3]);
        s.skip += keep(uint64_t{(pack ? g.pack_skip_px : g.unpack_skip_px) / n[0]} * n[3]);
    }
    uint32_t rows = blocks(h);
    if (n[3] && n[1]) {
        s.skip += keep((pack ? g.pack_skip_rows : g.unpack_skip_rows) / n[1] * s.row);
        if (sliced && img_h) rows = units(img_h, n[1]);
    }
    s.image = keep(rows * s.row);
    if (sliced && n[3] && n[2]) s.skip += keep((pack ? g.pack_skip_imgs : g.unpack_skip_imgs) / n[2] * s.image);
    if (w && h && d) s.bytes = s.skip + keep((d - 1u) * s.image) + keep((blocks(h) - 1u) * s.row) + line;
    if (large) s.bytes = ~uint64_t{0};
    return s;
}

const GlCompImage* comp_find(const GlTexture& t, uint32_t level, uint32_t face) { return find(t.serial, level, face); }

uint32_t comp_size(const GlCompImage& im) { return static_cast<uint32_t>(comp_bytes(im.fmt, im.w, im.h, im.d)); }

GlCompImage comp_layer(const GlCompImage& im, uint32_t z) {
    GlCompImage r = im;
    r.blocks += static_cast<size_t>(comp_bytes(im.fmt, im.w, im.h, z)), r.d = 1u, r.z = z;
    return r;
}

void comp_drop(uint32_t serial, uint32_t level, uint32_t face) {
    if (GlCompImage* im = find(serial, level, face)) remove(*im);
}

void comp_drop_all(uint32_t serial) {
    DynArray<GlCompImage>& v = ctx().comp_images;
    for (size_t i = 0; i < v.count;)
        if (v[i].serial == serial) remove(v[i]);
        else ++i;
}

// The images of v alias the memory of those of t; faces of cube maps move into one allocation first
void comp_view(GlTexture& t, GlTexture& v, const ViewRange& r) {
    DynArray<GlCompImage>& all = ctx().comp_images;
    const bool from_cube = t.target == GL_TEXTURE_CUBE_MAP, to_cube = v.target == GL_TEXTURE_CUBE_MAP;
    for (uint32_t l = 0; l < r.levels; ++l) {
        const uint32_t sl = r.level + l;
        const GlCompImage* im = comp_find(t, sl, from_cube ? 0u : kCubeFaces);
        if (!im) return;
        const size_t layer = static_cast<size_t>(comp_bytes(im->fmt, im->w, im->h, 1u));
        bool joined = true;
        for (uint32_t f = 1; from_cube && f < kCubeFaces; ++f) joined &= comp_find(t, sl, f)->blocks == im->blocks + f * layer;
        if (!joined) {
            uint8_t* mem = mem_new(layer * kCubeFaces);
            if (!mem) return set_err(GL_OUT_OF_MEMORY);
            mem_users(mem) = kCubeFaces;
            for (uint32_t f = 0; f < kCubeFaces; ++f) {
                GlCompImage& face = *find(t.serial, sl, f);
                __builtin_memcpy(mem + f * layer, face.blocks, layer);
                mem_drop(face.mem);
                face.mem = mem, face.blocks = mem + f * layer;
            }
        }
        const GlCompImage src = *im;
        for (uint32_t f = 0; f < (to_cube ? kCubeFaces : 1u); ++f) {
            const size_t n = all.count;
            if (!all.resize(n + 1u)) return set_err(GL_OUT_OF_MEMORY);
            all[n] = GlCompImage{v.serial, l, to_cube ? f : kCubeFaces, src.w, src.h, to_cube ? 1u : r.layers, v.ifmt,
                                 comp_fmt(static_cast<GLint>(v.ifmt)), src.blocks + (r.layer + f) * layer, 0u, src.mem};
            ++mem_users(src.mem);
        }
    }
}

void comp_release() {
    DynArray<GlCompImage>& v = ctx().comp_images;
    for (size_t i = 0; i < v.count; ++i) mem_drop(v[i].mem);
    v.release();
}

// Texels of texel_words(); 8 bits for all formats when bytes
static bool comp_texels(const GlCompImage& im, uint32_t x, uint32_t y, uint32_t w, uint32_t h, DynArray<uint32_t>& out, bool bytes) {
    const bool flt = gpu::bc::is_wide(im.fmt) && !bytes;
    if (!out.resize(size_t{w} * h * (flt ? 2u : 1u))) return set_err(GL_OUT_OF_MEMORY), false;
    const uint32_t bb = gpu::bc::block_bytes(im.fmt), stride = blocks(im.w) * bb;
    for (uint32_t by = y / 4u; by * 4u < y + h; ++by)
        for (uint32_t bx = x / 4u; bx * 4u < x + w; ++bx) {
            uint8_t t[64];
            uint16_t hf[48];
            const uint8_t* const blk = im.blocks + size_t{by} * stride + size_t{bx} * bb;
            if (gpu::bc::is_wide(im.fmt)) gpu::bc::decode_float(im.fmt, blk, hf);
            else gpu::bc::decode(im.fmt, blk, t);
            for (uint32_t i = 0; gpu::bc::is_wide(im.fmt) && bytes && i < 16u; ++i) {
                for (uint32_t c = 0; c < 3u; ++c) t[4u * i + c] = static_cast<uint8_t>(clamp01(gpu::sw::h2f(hf[3u * i + c])) * 255.0f + 0.5f);
                t[4u * i + 3u] = 255;
            }
            for (uint32_t i = 0; i < 16u; ++i) {
                const uint32_t tx = bx * 4u + i % 4u, ty = by * 4u + i / 4u;
                if (tx < x || ty < y || tx >= x + w || ty >= y + h) continue;
                if (flt) {
                    auto* o = reinterpret_cast<uint16_t*>(out.data) + 4u * (size_t{ty - y} * w + (tx - x));
                    o[0] = hf[3u * i], o[1] = hf[3u * i + 1u], o[2] = hf[3u * i + 2u], o[3] = 0x3c00u;
                    continue;
                }
                out[size_t{ty - y} * w + (tx - x)] = uint32_t{t[4u * i + 3u]} << 24 | uint32_t{t[4u * i]} << 16 |
                                                     uint32_t{t[4u * i + 1u]} << 8 | t[4u * i + 2u];
            }
        }
    return true;
}

bool comp_decode(const GlCompImage& im, uint32_t x, uint32_t y, uint32_t w, uint32_t h, DynArray<uint32_t>& out) {
    return comp_texels(im, x, y, w, h, out, true);
}
bool comp_decode_half(const GlCompImage& im, uint32_t x, uint32_t y, uint32_t w, uint32_t h, DynArray<uint32_t>& out) {
    return comp_texels(im, x, y, w, h, out, false);
}

void comp_tex_image(GlTexture& t, uint32_t k, uint32_t face, uint32_t level, GLenum ifmt, uint32_t w, uint32_t h,
                    uint32_t d, GLenum format, GLenum type, const void* pixels) {
    GlCompImage im{0u, level, face, w, h, d, ifmt, comp_fmt(static_cast<GLint>(ifmt)), nullptr, 0u, nullptr};
    const size_t n = comp_size(im);
    DynArray<uint32_t> px{};
    if (!(im.blocks = mem_new(n))) return set_err(GL_OUT_OF_MEMORY);
    if (!pixels) __builtin_memset(im.blocks, 0, n);
    for (uint32_t z = 0; pixels && z < d; ++z) {
        if (!unpack(ifmt, k, w, h, z, format, type, pixels, px)) return px.release(), mem_drop(im.blocks);
        GlCompImage one = comp_layer(im, z);
        encode(one, 0u, 0u, w, h, px.data);
    }
    px.release();
    define(t, k, level, face, ifmt, w, h, d, im.blocks);
    changed(t, k, level, face);
}

void comp_tex_sub_image(GlTexture& t, uint32_t k, uint32_t face, uint32_t level, GLint x, GLint y, GLint z, GLsizei w, GLsizei h,
                        GLsizei d, GLenum format, GLenum type, const void* pixels) {
    GlCompImage* im = find(t.serial, level, face);
    if (!im || !block_rect(*im, x, y, w, h) || !pixels || !w || !h) return;
    const uint32_t ux = static_cast<uint32_t>(x), uy = static_cast<uint32_t>(y);
    const uint32_t uw = static_cast<uint32_t>(w), uh = static_cast<uint32_t>(h);
    DynArray<uint32_t> px{};
    flush_tris();
    for (uint32_t i = 0; i < static_cast<uint32_t>(d); ++i) {
        if (!unpack(im->ifmt, k, uw, uh, i, format, type, pixels, px)) break;
        GlCompImage one = comp_layer(*im, static_cast<uint32_t>(z) + i);
        encode(one, ux, uy, uw, uh, px.data);
        glsl_comp_upload(t, one, ux, uy, uw, uh);
    }
    px.release();
    changed(t, k, level, face);
}

// The framebuffer rectangle is read back and compressed
void comp_copy_sub_image(GlTexture& t, uint32_t k, uint32_t face, uint32_t level, GLint xoff, GLint yoff, GLint zoff,
                         GLint x, GLint y, GLsizei w, GLsizei h) {
    const GlCompImage* im = find(t.serial, level, face);
    if (!im || !fb_read_pixels_ok() || !block_rect(*im, xoff, yoff, w, h) || !w || !h) return;
    DynArray<uint32_t> px{};
    const uint32_t words = texel_words(im->fmt);
    const GLenum format = words > 1u ? GL_RGBA : GL_BGRA, type = words > 1u ? GL_HALF_FLOAT : GL_UNSIGNED_BYTE;
    if (!px.resize(static_cast<size_t>(w) * static_cast<size_t>(h) * words)) return set_err(GL_OUT_OF_MEMORY);
    raw_read(x, y, w, h, format, type, px.data);
    with_packed_transfer([&] {
        comp_tex_sub_image(t, k, face, level, xoff, yoff, zoff, w, h, 1, format, type, px.data);
    });
    px.release();
}

// Each level a 2x2 box reduction of the decoded one above, compressed again
void comp_gen_mips(GlTexture& t) {
    const bool cube = t.target == GL_TEXTURE_CUBE_MAP;
    const uint32_t k = cube ? kTgtCube : tex_layered(t) || t.target == GL_TEXTURE_3D ? tex_tgt(t.target) : kTgt2D;
    for (uint32_t f = cube ? 0u : kCubeFaces; f < (cube ? kCubeFaces : kCubeFaces + 1u); ++f) {
        const GlCompImage* base = comp_find(t, 0u, f);
        if (!base) continue;
        const GLenum ifmt = base->ifmt;
        const uint32_t n = texel_words(base->fmt);
        uint32_t w = base->w, h = base->h, d = base->d;
        DynArray<uint32_t> px{}, one{}; // all layers, and one
        auto quit = [&](GLenum e) { px.release(), one.release(), set_err(e); };
        if (!px.resize(size_t{w} * h * d * n)) return quit(GL_OUT_OF_MEMORY);
        for (uint32_t z = 0; z < d; ++z) {
            if (!comp_decode_half(comp_layer(*base, z), 0u, 0u, w, h, one)) return quit(GL_OUT_OF_MEMORY);
            __builtin_memcpy(px.data + size_t{z} * w * h * n, one.data, size_t{w} * h * n * 4u);
        }
        for (uint32_t l = 1; (w > 1u || h > 1u || (k == kTgt3D && d > 1u)) && l < t.pipe_levels; ++l) {
            const bool deep = k == kTgt3D && d > 1u;
            const uint32_t nw = w > 1u ? w / 2u : 1u, nh = h > 1u ? h / 2u : 1u, nd = deep ? d / 2u : d, sx = w > 1u ? 1u : 0u, sy = h > 1u ? 1u : 0u;
            for (uint32_t z = 0; z < nd; ++z)
                for (uint32_t y = 0; y < nh; ++y)
                    for (uint32_t x = 0; x < nw; ++x) {
                        // In place: the destination never passes the source texels still to be read
                        const size_t a = ((size_t{z} << deep) * h + (size_t{y} << sy)) * w + (size_t{x} << sx), o = (size_t{z} * nh + y) * nw + x;
                        const size_t p[8] = {a, a + sx, a + size_t{sy} * w, a + size_t{sy} * w + sx, a + size_t{w} * h, a + size_t{w} * h + sx,
                                             a + size_t{w} * h + size_t{sy} * w, a + size_t{w} * h + size_t{sy} * w + sx};
                        const uint32_t cnt = deep ? 8u : 4u;
                        if (n > 1u) {
                            auto* hf = reinterpret_cast<uint16_t*>(px.data);
                            float sum[4] = {};
                            for (uint32_t q = 0; q < cnt; ++q)
                                for (uint32_t c = 0; c < 4u; ++c) sum[c] += gpu::sw::h2f(hf[4u * p[q] + c]);
                            for (uint32_t c = 0; c < 4u; ++c) hf[4u * o + c] = gpu::sw::f2h(sum[c] / static_cast<float>(cnt));
                            continue;
                        }
                        uint32_t v = 0u;
                        for (uint32_t b = 0; b < 32u; b += 8u) {
                            uint32_t sum = cnt / 2u;
                            for (uint32_t q = 0; q < cnt; ++q) sum += px[p[q]] >> b & 0xffu;
                            v |= sum / cnt << b;
                        }
                        px[o] = v;
                    }
            d = nd;
            w = nw, h = nh;
            if (const GlCompImage* have = t.immutable ? comp_find(t, l, f) : nullptr) { // in place, for the views of it
                for (uint32_t z = 0; z < d; ++z) {
                    GlCompImage lay = comp_layer(*have, z);
                    encode(lay, 0u, 0u, w, h, px.data + size_t{z} * w * h * n);
                    glsl_comp_upload(t, lay, 0u, 0u, w, h);
                }
                continue;
            }
            GlCompImage im{0u, l, f, w, h, d, ifmt, comp_fmt(static_cast<GLint>(ifmt)), nullptr, 0u, nullptr};
            if (!(im.blocks = mem_new(comp_size(im)))) return quit(GL_OUT_OF_MEMORY);
            for (uint32_t z = 0; z < d; ++z) {
                GlCompImage lay = comp_layer(im, z);
                encode(lay, 0u, 0u, w, h, px.data + size_t{z} * w * h * n);
            }
            define(t, k, l, f, ifmt, w, h, d, im.blocks);
        }
        px.release(), one.release();
    }
    if (k == kTgt2D) t.gem_stale = false;
}

} // namespace glint

using namespace glint;

namespace {

// Bytes a command reads that passes size bytes of blocks: more where the pixel store state spreads them
uint64_t source_bytes(bool sliced, GLenum ifmt, GLsizei w, GLsizei h, GLsizei d, GLsizei size) {
    const PipeFmt f = comp_fmt(static_cast<GLint>(ifmt));
    if (!ctx().unpack_block[3] || f == PipeFmt::kNone || w <= 0 || h <= 0 || d <= 0) return static_cast<uint64_t>(size);
    return block_store(false, sliced, f, static_cast<uint32_t>(w), static_cast<uint32_t>(h), static_cast<uint32_t>(d)).bytes;
}

void comp_image(bool sliced, GLenum target, GLint level, GLenum ifmt, GLsizei width, GLsizei height, GLsizei depth,
                GLint border, GLsizei size, const void* data) {
    const bool proxy = sliced ? comp_sliced(proxy_tgt(target), static_cast<GLint>(ifmt)) && tgt_ok(proxy_tgt(target))
                              : target == GL_PROXY_TEXTURE_2D || target == GL_PROXY_TEXTURE_CUBE_MAP;
    if (size < 0) return set_err(GL_INVALID_VALUE);
    if (proxy) {
        if (begin_reject()) return;
        if (comp_fmt(static_cast<GLint>(ifmt)) == PipeFmt::kNone) return set_err(GL_INVALID_ENUM);
        return (void)tex_image_args(proxy_tgt(target), true, level, static_cast<GLint>(ifmt), width, height, depth,
                                    border, GL_RGBA, GL_UNSIGNED_BYTE);
    }
    const uint64_t bytes = source_bytes(sliced, ifmt, width, height, depth, size);
    UnpackSource us(bytes, 1u, data);
    if (!us.ok) return;
    if (gl_compile_data(data, static_cast<size_t>(bytes), [=, st = UnpackState::save()](const void* d_) {
            const UnpackState prev = UnpackState::save();
            st.apply();
            comp_image(sliced, target, level, ifmt, width, height, depth, border, size, d_);
            prev.apply(); }))
        return;
    if (begin_reject()) return;
    uint32_t face;
    const uint32_t k = comp_target(target, ifmt, sliced, face);
    const PipeFmt f = comp_fmt(static_cast<GLint>(ifmt));
    if (sliced && target == GL_TEXTURE_3D && gpu::bc::is_etc2(f)) return set_err(GL_INVALID_OPERATION);
    if (k == kTgtCount || f == PipeFmt::kNone) return set_err(GL_INVALID_ENUM);
    if (border && gpu::bc::is_etc2(f)) return set_err(GL_INVALID_OPERATION);
    if (border) return set_err(GL_INVALID_VALUE);
    if (!tex_image_args(k, false, level, static_cast<GLint>(ifmt), width, height, depth, 0, GL_RGBA, GL_UNSIGNED_BYTE)) return;
    const uint32_t w = static_cast<uint32_t>(width), h = static_cast<uint32_t>(height), d = static_cast<uint32_t>(depth);
    if (static_cast<uint64_t>(size) != comp_bytes(f, w, h, d)) return set_err(GL_INVALID_VALUE);
    if (!block_store_ok(false, sliced)) return;
    GlTexture* t = bound(k);
    if (!t || !ctx().ready || !w || !h || !d) return;
    auto* blk = mem_new(static_cast<size_t>(size));
    if (!blk) return set_err(GL_OUT_OF_MEMORY);
    const BlockStore st = block_store(false, sliced, f, w, h, d);
    const size_t row = blocks(w) * gpu::bc::block_bytes(f);
    const auto* src = data ? static_cast<const uint8_t*>(data) + st.skip : nullptr;
    for (uint32_t z = 0; data && z < d; ++z)
        for (uint32_t r = 0; r < blocks(h); ++r)
            __builtin_memcpy(blk + (size_t{z} * blocks(h) + r) * row, src + z * st.image + r * st.row, row);
    if (!data) __builtin_memset(blk, 0, static_cast<size_t>(size));
    const uint32_t l = static_cast<uint32_t>(level);
    define(*t, k, l, face, ifmt, w, h, d, blk);
    changed(*t, k, l, face);
}

void comp_sub_image(bool sliced, GLenum target, GLint level, GLint xoffset, GLint yoffset, GLint zoffset, GLsizei width,
                    GLsizei height, GLsizei depth, GLenum format, GLsizei size, const void* data) {
    if (size < 0) return set_err(GL_INVALID_VALUE);
    const uint64_t bytes = source_bytes(sliced, format, width, height, depth, size);
    UnpackSource us(bytes, 1u, data);
    if (!us.ok) return;
    if (gl_compile_data(data, static_cast<size_t>(bytes), [=, st = UnpackState::save()](const void* d_) {
            const UnpackState prev = UnpackState::save();
            st.apply();
            comp_sub_image(sliced, target, level, xoffset, yoffset, zoffset, width, height, depth, format, size, d_);
            prev.apply(); }))
        return;
    if (begin_reject()) return;
    uint32_t face;
    const uint32_t k = comp_target(target, format, sliced, face);
    const PipeFmt f = comp_fmt(static_cast<GLint>(format));
    if (k == kTgtCount || f == PipeFmt::kNone) return set_err(GL_INVALID_ENUM);
    if (level < 0 || level >= 32) return set_err(GL_INVALID_VALUE);
    GlTexture* t = bound(k);
    if (!t) return;
    const uint32_t l = static_cast<uint32_t>(level);
    const GlCompImage* im = comp_find(*t, l, face);
    if (!im || im->ifmt != format) return set_err(GL_INVALID_OPERATION);
    if (zoffset < 0 || depth < 0 || int64_t{zoffset} + depth > im->d) return set_err(GL_INVALID_VALUE);
    if (!block_rect(*im, xoffset, yoffset, width, height)) return;
    const uint32_t x = static_cast<uint32_t>(xoffset), y = static_cast<uint32_t>(yoffset);
    const uint32_t w = static_cast<uint32_t>(width), h = static_cast<uint32_t>(height), d = static_cast<uint32_t>(depth);
    if (static_cast<uint64_t>(size) != comp_bytes(f, w, h, d)) return set_err(GL_INVALID_VALUE);
    if (!block_store_ok(false, sliced)) return;
    if (!data || !w || !h || !d) return;
    flush_tris();
    const uint32_t bb = gpu::bc::block_bytes(f), stride = blocks(im->w) * bb, row = blocks(w) * bb;
    const BlockStore st = block_store(false, sliced, f, w, h, d);
    const auto* src = static_cast<const uint8_t*>(data) + st.skip;
    for (uint32_t z = 0; z < d; ++z) {
        const GlCompImage one = comp_layer(*im, static_cast<uint32_t>(zoffset) + z);
        for (uint32_t r = 0; r < blocks(h); ++r)
            __builtin_memcpy(one.blocks + size_t{y / 4u + r} * stride + size_t{x / 4u} * bb, src + z * st.image + r * st.row, row);
        glsl_comp_upload(*t, one, x, y, w, h);
    }
    changed(*t, k, l, face);
}

} // namespace

extern "C" {

void glCompressedTexImage2D(GLenum target, GLint level, GLenum internalformat, GLsizei width, GLsizei height,
                            GLint border, GLsizei imageSize, const void* data) {
    comp_image(false, target, level, internalformat, width, height, 1, border, imageSize, data);
}
void glCompressedTexImage3D(GLenum target, GLint level, GLenum internalformat, GLsizei width, GLsizei height, GLsizei depth,
                            GLint border, GLsizei imageSize, const void* data) {
    comp_image(true, target, level, internalformat, width, height, depth, border, imageSize, data);
}

void glCompressedTexSubImage2D(GLenum target, GLint level, GLint xoffset, GLint yoffset, GLsizei width, GLsizei height,
                               GLenum format, GLsizei imageSize, const void* data) {
    comp_sub_image(false, target, level, xoffset, yoffset, 0, width, height, 1, format, imageSize, data);
}
void glCompressedTexSubImage3D(GLenum target, GLint level, GLint xoffset, GLint yoffset, GLint zoffset, GLsizei width,
                               GLsizei height, GLsizei depth, GLenum format, GLsizei imageSize, const void* data) {
    comp_sub_image(true, target, level, xoffset, yoffset, zoffset, width, height, depth, format, imageSize, data);
}
void glCompressedTexImage1D(GLenum, GLint, GLenum, GLsizei, GLint, GLsizei, const void*) {
    if (!begin_reject()) set_err(GL_INVALID_ENUM);
}
void glCompressedTexSubImage1D(GLenum, GLint, GLint, GLsizei, GLenum, GLsizei, const void*) {
    if (!begin_reject()) set_err(GL_INVALID_ENUM);
}

void glGetCompressedTexImage(GLenum target, GLint level, void* img) {
    if (begin_reject()) return;
    const GlContext& g = ctx();
    const uint32_t face = cube_face(target), k = face < kCubeFaces ? kTgtCube : tex_img_tgt(target);
    if (k == kTgtCount || target == GL_TEXTURE_CUBE_MAP) return set_err(GL_INVALID_ENUM);
    if (level < 0 || level >= static_cast<GLint>(abi::kMaxTexLevels)) return set_err(GL_INVALID_VALUE);
    const GlTexture* t = find_tex(g, g.tex_units[g.active_tex_unit].bound[k]);
    const GlCompImage* im = t ? comp_find(*t, static_cast<uint32_t>(level), face) : nullptr;
    if (!im) return set_err(GL_INVALID_OPERATION);
    const bool sliced = tgt_depth_layers(k) || k == kTgt3D;
    if (!block_store_ok(true, sliced)) return;
    const BlockStore st = block_store(true, sliced, im->fmt, im->w, im->h, im->d);
    const void* p = img;
    if (!px_buffer_range(true, st.bytes, 1u, p) || !p) return;
    auto* dst = static_cast<uint8_t*>(const_cast<void*>(p)) + st.skip;
    const size_t row = blocks(im->w) * gpu::bc::block_bytes(im->fmt);
    for (uint32_t z = 0; z < im->d; ++z)
        for (uint32_t r = 0; r < blocks(im->h); ++r)
            __builtin_memcpy(dst + z * st.image + r * st.row, im->blocks + (size_t{z} * blocks(im->h) + r) * row, row);
    px_buffer_written();
}

} // extern "C"
