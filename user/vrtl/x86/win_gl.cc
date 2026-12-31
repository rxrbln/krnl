// vrtl: Win32 opengl32.dll, wgl*, glu32.dll & gdi32 PixelFormat bridge to krnl libGL (hardware GPU 3D)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "win.h"

#include <tuple>
#include <type_traits>
#include <utility>

#include "GL/gl.h"
#include "gl/gl_client.h"
#include "common/math.h"
#include "libc/stdio.h"
#include "libc/string.h"

namespace vrtl {

namespace {

bool legacy_gl_exports() {
    const char* value = ::getenv("VRTL_WIN_GL_LEGACY");
    return value && value[0] == '1' && !value[1];
}

inline float u2f(uint32_t u) {
    float f = 0.0f;
    memcpy(&f, &u, 4u);
    return f;
}

inline uint32_t f2u(float f) {
    uint32_t u = 0u;
    memcpy(&u, &f, 4u);
    return u;
}

// libGL reads numbers in the byte order of the host: arrays of the guest become calls there (gl_element), without buffer objects
constexpr bool kGlSwap = abi::is_big_endian();

inline float farg(const Win& w, const abi::x86::VmRegs& regs, uint32_t slot) {
    return u2f(w.arg(regs, slot));
}

inline double darg(const Win& w, const abi::x86::VmRegs& regs, uint32_t slot) {
    const uint64_t lo = w.arg(regs, slot);
    const uint64_t hi = w.arg(regs, slot + 1u);
    const uint64_t u = lo | (hi << 32);
    double d = 0.0;
    memcpy(&d, &u, 8u);
    return d;
}

// 256 KiB batched immediate-mode OpenGL command ring.
// Buffers glBegin/glVertex*/glTexCoord*/glColor*/glNormal*/glRectf/glEnd in a compact flat
// 32-bit word buffer and replays them in one tight loop into libGL on flush.
struct GlCmdRing {
    static constexpr uint32_t kCapacityBytes = 256u * 1024u;
    static constexpr uint32_t kCapacityWords = kCapacityBytes / sizeof(uint32_t);

    enum Op : uint32_t {
        kBegin = 1u,
        kEnd,
        kVertex2f,
        kVertex3f,
        kVertex4f,
        kTexCoord1f,
        kTexCoord2f,
        kMultiTexCoord2f,
        kColor3ub,
        kColor4ub,
        kColor3f,
        kColor4f,
        kNormal3f,
        kRectf,
    };

    uint32_t words[kCapacityWords]{};
    uint32_t pos = 0u;

    inline void reserve(uint32_t need) {
        if (__builtin_expect(pos + need > kCapacityWords, 0)) flush();
    }

    inline void push1(uint32_t op) {
        reserve(1u);
        words[pos++] = op;
    }
    inline void push2(uint32_t op, uint32_t a) {
        reserve(2u);
        uint32_t* p = words + pos;
        p[0] = op;
        p[1] = a;
        pos += 2u;
    }
    inline void push3(uint32_t op, uint32_t a, uint32_t b) {
        reserve(3u);
        uint32_t* p = words + pos;
        p[0] = op;
        p[1] = a;
        p[2] = b;
        pos += 3u;
    }
    inline void push4(uint32_t op, uint32_t a, uint32_t b, uint32_t c) {
        reserve(4u);
        uint32_t* p = words + pos;
        p[0] = op;
        p[1] = a;
        p[2] = b;
        p[3] = c;
        pos += 4u;
    }
    inline void push5(uint32_t op, uint32_t a, uint32_t b, uint32_t c, uint32_t d) {
        reserve(5u);
        uint32_t* p = words + pos;
        p[0] = op;
        p[1] = a;
        p[2] = b;
        p[3] = c;
        p[4] = d;
        pos += 5u;
    }

    void flush() {
        const uint32_t n = pos;
        if (!n) return;
        pos = 0u;
        const uint32_t* p = words;
        const uint32_t* const end = words + n;
        while (p < end) {
            switch (*p++) {
            case kBegin:
                glBegin(p[0]);
                p += 1u;
                break;
            case kEnd:
                glEnd();
                break;
            case kVertex2f:
                glVertex2f(u2f(p[0]), u2f(p[1]));
                p += 2u;
                break;
            case kVertex3f:
                glVertex3f(u2f(p[0]), u2f(p[1]), u2f(p[2]));
                p += 3u;
                break;
            case kVertex4f:
                glVertex4f(u2f(p[0]), u2f(p[1]), u2f(p[2]), u2f(p[3]));
                p += 4u;
                break;
            case kTexCoord1f:
                glTexCoord1f(u2f(p[0]));
                p += 1u;
                break;
            case kTexCoord2f:
                glTexCoord2f(u2f(p[0]), u2f(p[1]));
                p += 2u;
                break;
            case kMultiTexCoord2f:
                glMultiTexCoord2f(p[0], u2f(p[1]), u2f(p[2]));
                p += 3u;
                break;
            case kColor3ub: {
                const uint32_t c = p[0];
                glColor3ub(static_cast<GLubyte>(c), static_cast<GLubyte>(c >> 8), static_cast<GLubyte>(c >> 16));
                p += 1u;
                break;
            }
            case kColor4ub: {
                const uint32_t c = p[0];
                glColor4ub(static_cast<GLubyte>(c), static_cast<GLubyte>(c >> 8),
                           static_cast<GLubyte>(c >> 16), static_cast<GLubyte>(c >> 24));
                p += 1u;
                break;
            }
            case kColor3f:
                glColor3f(u2f(p[0]), u2f(p[1]), u2f(p[2]));
                p += 3u;
                break;
            case kColor4f:
                glColor4f(u2f(p[0]), u2f(p[1]), u2f(p[2]), u2f(p[3]));
                p += 4u;
                break;
            case kNormal3f:
                glNormal3f(u2f(p[0]), u2f(p[1]), u2f(p[2]));
                p += 3u;
                break;
            case kRectf:
                glRectf(u2f(p[0]), u2f(p[1]), u2f(p[2]), u2f(p[3]));
                p += 4u;
                break;
            default:
                return;
            }
        }
    }
};

struct GlState {
    GlCmdRing* ring = nullptr;
};

GlState g_gl_state;

inline GlCmdRing& gl_ring() {
    if (__builtin_expect(!g_gl_state.ring, 0)) g_gl_state.ring = new GlCmdRing();
    return *g_gl_state.ring;
}

inline void gl_ring_flush() {
    if (__builtin_expect(g_gl_state.ring && g_gl_state.ring->pos != 0u, 0)) g_gl_state.ring->flush();
}

inline void gl_ring_release() {
    delete g_gl_state.ring;
    g_gl_state.ring = nullptr;
}

inline uint32_t gl_get_count(GLenum pname) {
    switch (pname) {
    case GL_VIEWPORT:
    case GL_SCISSOR_BOX:
    case GL_COLOR_CLEAR_VALUE:
    case GL_COLOR_WRITEMASK:
    case GL_CURRENT_COLOR:
    case GL_FOG_COLOR:
    case GL_LIGHT_MODEL_AMBIENT:
    case 0x0B03 /* GL_CURRENT_TEXTURE_COORDS */:
    case 0x0B04 /* GL_CURRENT_RASTER_COLOR */:
    case 0x0B06 /* GL_CURRENT_RASTER_TEXTURE_COORDS */:
    case 0x0B07 /* GL_CURRENT_RASTER_POSITION */:
    case 0x0B80 /* GL_ACCUM_CLEAR_VALUE */:
    case 0x0DD2 /* GL_MAP2_GRID_DOMAIN */:
    case 0x8005 /* GL_BLEND_COLOR */:
        return 4u;
    case GL_CURRENT_NORMAL:
    case 0x8129 /* GL_POINT_DISTANCE_ATTENUATION */:
        return 3u;
    case GL_DEPTH_RANGE:
    case GL_MAX_VIEWPORT_DIMS:
    case GL_POLYGON_MODE:
    case GL_ALIASED_LINE_WIDTH_RANGE:
    case GL_ALIASED_POINT_SIZE_RANGE:
    case 0x0B12 /* GL_POINT_SIZE_RANGE / GL_SMOOTH_POINT_SIZE_RANGE */:
    case 0x0B22 /* GL_LINE_WIDTH_RANGE / GL_SMOOTH_LINE_WIDTH_RANGE */:
    case 0x0DD0 /* GL_MAP1_GRID_DOMAIN */:
    case 0x0DD3 /* GL_MAP2_GRID_SEGMENTS */:
        return 2u;
    case GL_MODELVIEW_MATRIX:
    case GL_PROJECTION_MATRIX:
    case GL_TEXTURE_MATRIX:
    case 0x80B1 /* GL_COLOR_MATRIX */:
    case 0x84E3 /* GL_TRANSPOSE_MODELVIEW_MATRIX */:
    case 0x84E4 /* GL_TRANSPOSE_PROJECTION_MATRIX */:
    case 0x84E5 /* GL_TRANSPOSE_TEXTURE_MATRIX */:
    case 0x84E6 /* GL_TRANSPOSE_COLOR_MATRIX */:
    case 0x8641 /* GL_CURRENT_MATRIX_ARB */:
        return 16u;
    default:
        return 1u;
    }
}

} // namespace

// ============================================================================
// Shared libGL context lifecycle & 2D DirectDraw presentation over GL
// ============================================================================

bool Win::ensure_gl_context(uint32_t w, uint32_t h) {
    if (!_allow_window) return false;
    if (w < 64u) w = 640u;
    if (h < 64u) h = 480u;
    if (w > 2048u) w = 2048u;
    if (h > 2048u) h = 2048u;

    if (_gl_active) {
        if (_gl_width == w && _gl_height == h) return true;
        destroy_gl_context();
    }
    if (_window) {
        _window->hide();
        _window.reset();
    }

    glWindowTitle(_gl_title.empty() ? "vrtl Win32" : _gl_title.c_str());
    if (!glCreateWindowContext(GL_TRUE, static_cast<GLsizei>(w), static_cast<GLsizei>(h))) {
        fprintf(stderr, "vrtl[win:gl]: glCreateWindowContext(%ux%u) failed\n", w, h);
        return false;
    }
    _gl_active = true;
    _gl_width = glGetWidth();
    _gl_height = glGetHeight();
    _gl_has_hw3d = glHasHw3d();
    _gl_2d_tex = 0u;
    _gl_2d_tex_w = 0u;
    _gl_2d_tex_h = 0u;
    _gl_bound_vbo = 0u;
    _gl_bound_ibo = 0u;
    _gl_pack_align = 4u; _gl_pack_row_len = 0u; _gl_pack_skip_rows = 0u; _gl_pack_skip_pixels = 0u;
    _gl_unpack_align = 4u; _gl_unpack_row_len = 0u; _gl_unpack_skip_rows = 0u; _gl_unpack_skip_pixels = 0u;
    _gl_array_enabled = 0u;
    _gl_client_tex_unit = 0u;
    _gl_tex_array_enabled = 0u;
    for (auto& a : _gl_arrays) a = GlArrayState{};
    for (auto& a : _gl_tex_arrays) a = GlArrayState{};
    if (!g_gl_state.ring) g_gl_state.ring = new GlCmdRing();
    else g_gl_state.ring->pos = 0u;
    if (kGlSwap) {
        glPixelStorei(GL_UNPACK_SWAP_BYTES, 1);
        glPixelStorei(GL_PACK_SWAP_BYTES, 1);
    }
    glViewport(0, 0, static_cast<GLsizei>(_gl_width), static_cast<GLsizei>(_gl_height));
    fprintf(stderr, "vrtl[win:gl]: driver=%s %ux%u hw3d=%u depth=%u\n",
            glGetDriverName(), _gl_width, _gl_height,
            static_cast<unsigned>(_gl_has_hw3d), static_cast<unsigned>(glHasDepthBuffer()));
    return true;
}

void Win::destroy_gl_context() {
    _gl_bad_address = false;
    if (!_gl_active) {
        gl_ring_release();
        return;
    }
    gl_ring_flush();
    gl_ring_release();
    // Invalidate cached GL texture handles on all DirectDraw surfaces before tearing down the GL context
    for (size_t i = 1; i < _handles.size(); ++i) {
        if (_handles[i].kind == HandleKind::kDSurface && _handles[i].dds) {
            _handles[i].dds->gl_tex = 0u;
            _handles[i].dds->gl_tex_dirty = true;
        }
    }
    if (_gl_2d_tex) {
        const GLuint t = _gl_2d_tex;
        glDeleteTextures(1, &t);
        _gl_2d_tex = 0u;
    }
    _gl_2d_tex_w = 0u;
    _gl_2d_tex_h = 0u;
    glDestroyContext();
    _gl_active = false;
    _gl_has_hw3d = false;
    _gl_width = 0u;
    _gl_height = 0u;
    _gl_current_hglrc = 0u;
    _gl_current_hdc = 0u;
    _gl_bound_vbo = 0u;
    _gl_bound_ibo = 0u;
    _gl_pack_align = 4u; _gl_pack_row_len = 0u; _gl_pack_skip_rows = 0u; _gl_pack_skip_pixels = 0u;
    _gl_unpack_align = 4u; _gl_unpack_row_len = 0u; _gl_unpack_skip_rows = 0u; _gl_unpack_skip_pixels = 0u;
    _gl_array_enabled = 0u;
    _gl_client_tex_unit = 0u;
    _gl_tex_array_enabled = 0u;
    for (auto& a : _gl_arrays) a = GlArrayState{};
    for (auto& a : _gl_tex_arrays) a = GlArrayState{};
    _d3d_scene_rendered = false;
    _d3d_overlays.clear();
}

void Win::present_ddraw_via_gl(const uint32_t* argb_pixels, uint32_t w, uint32_t h) {
    if (!_gl_active || !argb_pixels || !w || !h) return;
    gl_ring_flush();
    const size_t npix = static_cast<size_t>(w) * h;
    _gl_2d_rgba.resize(npix);
    uint32_t* const rgba = _gl_2d_rgba.data();
    for (size_t i = 0; i < npix; ++i) {
        const uint32_t p = argb_pixels[i]; // 0xAARRGGBB -> GL_RGBA (R,G,B,A in memory = 0xAABBGGRR)
        rgba[i] = Vm::little(0xFF000000u | ((p & 0x00FF0000u) >> 16) | (p & 0x0000FF00u) | ((p & 0x000000FFu) << 16));
    }

    glPushAttrib(GL_ENABLE_BIT | GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_TEXTURE_BIT | GL_VIEWPORT_BIT);
    glViewport(0, 0, static_cast<GLsizei>(_gl_width), static_cast<GLsizei>(_gl_height));
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glDisable(GL_ALPHA_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_SCISSOR_TEST);
    glEnable(GL_TEXTURE_2D);

    if (!_gl_2d_tex) {
        GLuint t = 0;
        glGenTextures(1, &t);
        _gl_2d_tex = t;
    }
    glBindTexture(GL_TEXTURE_2D, _gl_2d_tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    if (_gl_2d_tex_w != w || _gl_2d_tex_h != h) {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, static_cast<GLsizei>(w), static_cast<GLsizei>(h),
                     0, GL_RGBA, GL_UNSIGNED_BYTE, _gl_2d_rgba.data());
        _gl_2d_tex_w = w;
        _gl_2d_tex_h = h;
    } else {
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, static_cast<GLsizei>(w), static_cast<GLsizei>(h),
                        GL_RGBA, GL_UNSIGNED_BYTE, _gl_2d_rgba.data());
    }

    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glOrtho(0.0, 1.0, 1.0, 0.0, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();

    glColor4f(1.0f, 1.0f, 1.0f, 1.0f);
    glBegin(GL_QUADS);
    glTexCoord2f(0.0f, 0.0f); glVertex2f(0.0f, 0.0f);
    glTexCoord2f(1.0f, 0.0f); glVertex2f(1.0f, 0.0f);
    glTexCoord2f(1.0f, 1.0f); glVertex2f(1.0f, 1.0f);
    glTexCoord2f(0.0f, 1.0f); glVertex2f(0.0f, 1.0f);
    glEnd();

    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    glPopAttrib();

    glSwapBuffers(false);
}

// ============================================================================
// Registration: gdi32 pixel format + opengl32.dll + glu32.dll
// ============================================================================

namespace {

// Win32 stdcall passes narrow scalars in a full slot and doubles in two.
template<class R, class... Args>
constexpr unsigned gl_slots(R (*)(Args...)) {
    return (0u + ... + (std::is_pointer_v<Args> || sizeof(Args) <= 4 ? 1u : 2u));
}

template<class T>
T gl_scalar(const Win& win, const abi::x86::VmRegs& regs, unsigned slot) {
    static_assert(!std::is_pointer_v<T>);
    if constexpr (std::is_same_v<T, GLdouble>) return darg(win, regs, slot);
    else if constexpr (std::is_same_v<T, GLfloat>) return farg(win, regs, slot);
    else return static_cast<T>(win.arg(regs, slot));
}

template<class R, class... Args, size_t... I>
uint32_t gl_scalars(const Win& win, const abi::x86::VmRegs& regs, R (*fn)(Args...), std::index_sequence<I...>) {
    constexpr unsigned widths[] = { (std::is_pointer_v<Args> || sizeof(Args) <= 4 ? 1u : 2u)..., 0u };
    auto slot = [&](size_t i) {
        unsigned offset = 0;
        for (size_t j = 0; j < i; ++j) offset += widths[j];
        return offset;
    };
    if constexpr (std::is_void_v<R>) {
        fn(gl_scalar<Args>(win, regs, slot(I))...);
        return 0;
    } else {
        return static_cast<uint32_t>(fn(gl_scalar<Args>(win, regs, slot(I))...));
    }
}

template<unsigned N, class R, class... Args>
uint32_t gl_invoke(const Win& win, const abi::x86::VmRegs& regs, R (*fn)(Args...)) {
    if constexpr (N == 0) {
        return gl_scalars(win, regs, fn, std::index_sequence_for<Args...>{});
    } else {
        // These APIs consume one vector immediately, or two for glRect*v.
        // Copy first so even unaligned guest doubles are safe.
        auto vectors = [&]<class T, class... Rest>(void (*call)(const T*, Rest...)) {
            static_assert(sizeof...(Rest) <= 1);
            T data[1 + sizeof...(Rest)][N];
            for (unsigned i = 0; i <= sizeof...(Rest); ++i) {
                const uint32_t addr = win.arg(regs, i);
                const auto* src = addr ? win.gptr(addr, sizeof(data[i])) : nullptr;
                if (!src) return;
                memcpy(data[i], src, sizeof(data[i]));
            }
            if constexpr (sizeof...(Rest)) call(data[0], data[1]);
            else call(data[0]);
        };
        vectors(fn);
        return 0;
    }
}

} // namespace

template<auto Fn, unsigned Components>
uint32_t Win::gl_forward(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    return gl_invoke<Components>(*this, regs, Fn);
}

uint32_t Win::wgl_create_layer_context(Machine& machine, abi::x86::VmRegs& regs) {
    return arg(regs, 1) == 0 ? wgl_create_context(machine, regs) : 0u;
}

void Win::register_gl() {
    // GDI32 OpenGL pixel format & buffer swap APIs
    auto g = [&](const char* name, uint8_t n, ApiFn fn) { register_api("gdi32.dll", name, 0, n, fn); };
    g("ChoosePixelFormat",   2, &Win::gdi_choose_pixel_format);
    g("SetPixelFormat",      3, &Win::gdi_set_pixel_format);
    g("DescribePixelFormat", 4, &Win::gdi_describe_pixel_format);
    g("GetPixelFormat",      1, &Win::k32_ret_one);
    g("SwapBuffers",         1, &Win::gdi_swap_buffers);

    // opengl32.dll (WGL + OpenGL 1.1..1.5 + ARB extensions; arg_count = number of 32-bit stack slots!)
    auto o = [&](const char* name, uint8_t slots, ApiFn fn) { register_api("opengl32.dll", name, 0, slots, fn); };
    // The vector forms take guest pointers, each exactly one 32-bit slot.
#define GL_SCALAR(fn) o(#fn, gl_slots(fn), &Win::gl_forward<fn>)
#define GL_VECTOR(fn, n) o(#fn, gl_slots(fn), &Win::gl_forward<fn, n>)
    GL_SCALAR(glAccum);
    GL_SCALAR(glClearAccum);
    GL_SCALAR(glClearIndex);
    GL_SCALAR(glColor3b);
    GL_VECTOR(glColor3bv, 3);
    GL_SCALAR(glColor3d);
    GL_VECTOR(glColor3dv, 3);
    GL_SCALAR(glColor3i);
    GL_VECTOR(glColor3iv, 3);
    GL_SCALAR(glColor3s);
    GL_VECTOR(glColor3sv, 3);
    GL_SCALAR(glColor3ui);
    GL_VECTOR(glColor3uiv, 3);
    GL_SCALAR(glColor3us);
    GL_VECTOR(glColor3usv, 3);
    GL_SCALAR(glColor4b);
    GL_VECTOR(glColor4bv, 4);
    GL_SCALAR(glColor4d);
    GL_VECTOR(glColor4dv, 4);
    GL_SCALAR(glColor4i);
    GL_VECTOR(glColor4iv, 4);
    GL_SCALAR(glColor4s);
    GL_VECTOR(glColor4sv, 4);
    GL_SCALAR(glColor4ui);
    GL_VECTOR(glColor4uiv, 4);
    GL_SCALAR(glColor4us);
    GL_VECTOR(glColor4usv, 4);
    GL_SCALAR(glCopyPixels);
    GL_SCALAR(glCopyTexImage1D);
    GL_SCALAR(glCopyTexSubImage1D);
    GL_SCALAR(glEdgeFlag);
    GL_VECTOR(glEdgeFlagv, 1);
    GL_SCALAR(glEvalCoord1d);
    GL_VECTOR(glEvalCoord1dv, 1);
    GL_SCALAR(glEvalCoord1f);
    GL_VECTOR(glEvalCoord1fv, 1);
    GL_SCALAR(glEvalCoord2d);
    GL_VECTOR(glEvalCoord2dv, 2);
    GL_SCALAR(glEvalCoord2f);
    GL_VECTOR(glEvalCoord2fv, 2);
    GL_SCALAR(glEvalMesh1);
    GL_SCALAR(glEvalMesh2);
    GL_SCALAR(glEvalPoint1);
    GL_SCALAR(glEvalPoint2);
    GL_SCALAR(glIndexMask);
    GL_SCALAR(glIndexd);
    GL_VECTOR(glIndexdv, 1);
    GL_SCALAR(glIndexf);
    GL_VECTOR(glIndexfv, 1);
    GL_SCALAR(glIndexi);
    GL_VECTOR(glIndexiv, 1);
    GL_SCALAR(glIndexs);
    GL_VECTOR(glIndexsv, 1);
    GL_SCALAR(glIndexub);
    GL_VECTOR(glIndexubv, 1);
    GL_SCALAR(glInitNames);
    GL_SCALAR(glIsList);
    GL_SCALAR(glLineStipple);
    GL_SCALAR(glLoadName);
    GL_SCALAR(glLogicOp);
    GL_SCALAR(glMapGrid1d);
    GL_SCALAR(glMapGrid1f);
    GL_SCALAR(glMapGrid2d);
    GL_SCALAR(glMapGrid2f);
    GL_SCALAR(glNormal3b);
    GL_VECTOR(glNormal3bv, 3);
    GL_VECTOR(glNormal3dv, 3);
    GL_SCALAR(glNormal3i);
    GL_VECTOR(glNormal3iv, 3);
    GL_SCALAR(glNormal3s);
    GL_VECTOR(glNormal3sv, 3);
    GL_SCALAR(glPassThrough);
    o("glPixelStoref", 2, &Win::gl_pixel_storef);
    GL_SCALAR(glPixelTransferf);
    GL_SCALAR(glPixelTransferi);
    GL_SCALAR(glPixelZoom);
    GL_SCALAR(glPopName);
    GL_SCALAR(glPushName);
    GL_SCALAR(glRasterPos2d);
    GL_VECTOR(glRasterPos2dv, 2);
    GL_VECTOR(glRasterPos2fv, 2);
    GL_VECTOR(glRasterPos2iv, 2);
    GL_SCALAR(glRasterPos2s);
    GL_VECTOR(glRasterPos2sv, 2);
    GL_SCALAR(glRasterPos3d);
    GL_VECTOR(glRasterPos3dv, 3);
    GL_SCALAR(glRasterPos3f);
    GL_VECTOR(glRasterPos3fv, 3);
    GL_SCALAR(glRasterPos3i);
    GL_VECTOR(glRasterPos3iv, 3);
    GL_SCALAR(glRasterPos3s);
    GL_VECTOR(glRasterPos3sv, 3);
    GL_SCALAR(glRasterPos4d);
    GL_VECTOR(glRasterPos4dv, 4);
    GL_SCALAR(glRasterPos4f);
    GL_VECTOR(glRasterPos4fv, 4);
    GL_SCALAR(glRasterPos4i);
    GL_VECTOR(glRasterPos4iv, 4);
    GL_SCALAR(glRasterPos4s);
    GL_VECTOR(glRasterPos4sv, 4);
    GL_SCALAR(glRectd);
    GL_VECTOR(glRectdv, 2);
    GL_VECTOR(glRectfv, 2);
    GL_SCALAR(glRecti);
    GL_VECTOR(glRectiv, 2);
    GL_SCALAR(glRects);
    GL_VECTOR(glRectsv, 2);
    GL_SCALAR(glRenderMode);
    GL_SCALAR(glTexCoord1d);
    GL_VECTOR(glTexCoord1dv, 1);
    GL_VECTOR(glTexCoord1fv, 1);
    GL_SCALAR(glTexCoord1i);
    GL_VECTOR(glTexCoord1iv, 1);
    GL_SCALAR(glTexCoord1s);
    GL_VECTOR(glTexCoord1sv, 1);
    GL_SCALAR(glTexCoord2i);
    GL_VECTOR(glTexCoord2iv, 2);
    GL_SCALAR(glTexCoord2s);
    GL_VECTOR(glTexCoord2sv, 2);
    GL_SCALAR(glTexCoord3d);
    GL_VECTOR(glTexCoord3dv, 3);
    GL_SCALAR(glTexCoord3f);
    GL_VECTOR(glTexCoord3fv, 3);
    GL_SCALAR(glTexCoord3i);
    GL_VECTOR(glTexCoord3iv, 3);
    GL_SCALAR(glTexCoord3s);
    GL_VECTOR(glTexCoord3sv, 3);
    GL_SCALAR(glTexCoord4d);
    GL_VECTOR(glTexCoord4dv, 4);
    GL_SCALAR(glTexCoord4f);
    GL_VECTOR(glTexCoord4fv, 4);
    GL_SCALAR(glTexCoord4i);
    GL_VECTOR(glTexCoord4iv, 4);
    GL_SCALAR(glTexCoord4s);
    GL_VECTOR(glTexCoord4sv, 4);
    GL_SCALAR(glTexGend);
    GL_SCALAR(glTexGenf);
    GL_SCALAR(glTexGeni);
    GL_VECTOR(glVertex2dv, 2);
    GL_VECTOR(glVertex2iv, 2);
    GL_SCALAR(glVertex2s);
    GL_VECTOR(glVertex2sv, 2);
    GL_VECTOR(glVertex3iv, 3);
    GL_SCALAR(glVertex3s);
    GL_VECTOR(glVertex3sv, 3);
    GL_SCALAR(glVertex4d);
    GL_VECTOR(glVertex4dv, 4);
    GL_SCALAR(glVertex4i);
    GL_VECTOR(glVertex4iv, 4);
    GL_SCALAR(glVertex4s);
    GL_VECTOR(glVertex4sv, 4);
#undef GL_VECTOR
#undef GL_SCALAR

    o("glAreTexturesResident", gl_slots(glAreTexturesResident), &Win::gl_texture_list<glAreTexturesResident>);
    o("glBitmap", gl_slots(glBitmap), &Win::gl_write_image<glBitmap>);
    o("glEdgeFlagPointer", gl_slots(glEdgeFlagPointer), &Win::gl_edge_flag_pointer);
    o("glFeedbackBuffer", gl_slots(glFeedbackBuffer), &Win::gl_render_buffer<glFeedbackBuffer>);
    o("glGetClipPlane", gl_slots(glGetClipPlane), &Win::gl_parameter<glGetClipPlane>);
    o("glGetLightfv", gl_slots(glGetLightfv), &Win::gl_parameter<glGetLightfv>);
    o("glGetLightiv", gl_slots(glGetLightiv), &Win::gl_parameter<glGetLightiv>);
    o("glGetMapdv", gl_slots(glGetMapdv), &Win::gl_read_map<glGetMapdv>);
    o("glGetMapfv", gl_slots(glGetMapfv), &Win::gl_read_map<glGetMapfv>);
    o("glGetMapiv", gl_slots(glGetMapiv), &Win::gl_read_map<glGetMapiv>);
    o("glGetMaterialfv", gl_slots(glGetMaterialfv), &Win::gl_parameter<glGetMaterialfv>);
    o("glGetMaterialiv", gl_slots(glGetMaterialiv), &Win::gl_parameter<glGetMaterialiv>);
    o("glGetPixelMapfv", gl_slots(glGetPixelMapfv), &Win::gl_read_pixel_map<glGetPixelMapfv>);
    o("glGetPixelMapuiv", gl_slots(glGetPixelMapuiv), &Win::gl_read_pixel_map<glGetPixelMapuiv>);
    o("glGetPixelMapusv", gl_slots(glGetPixelMapusv), &Win::gl_read_pixel_map<glGetPixelMapusv>);
    o("glGetPointerv", gl_slots(glGetPointerv), &Win::gl_get_pointer);
    o("glGetPolygonStipple", gl_slots(glGetPolygonStipple), &Win::gl_read_image<glGetPolygonStipple>);
    o("glGetTexEnvfv", gl_slots(glGetTexEnvfv), &Win::gl_parameter<glGetTexEnvfv>);
    o("glGetTexEnviv", gl_slots(glGetTexEnviv), &Win::gl_parameter<glGetTexEnviv>);
    o("glGetTexGendv", gl_slots(glGetTexGendv), &Win::gl_parameter<glGetTexGendv>);
    o("glGetTexGenfv", gl_slots(glGetTexGenfv), &Win::gl_parameter<glGetTexGenfv>);
    o("glGetTexGeniv", gl_slots(glGetTexGeniv), &Win::gl_parameter<glGetTexGeniv>);
    o("glGetTexImage", gl_slots(glGetTexImage), &Win::gl_read_image<glGetTexImage>);
    o("glGetTexLevelParameterfv", gl_slots(glGetTexLevelParameterfv), &Win::gl_parameter<glGetTexLevelParameterfv>);
    o("glGetTexLevelParameteriv", gl_slots(glGetTexLevelParameteriv), &Win::gl_parameter<glGetTexLevelParameteriv>);
    o("glGetTexParameterfv", gl_slots(glGetTexParameterfv), &Win::gl_parameter<glGetTexParameterfv>);
    o("glGetTexParameteriv", gl_slots(glGetTexParameteriv), &Win::gl_parameter<glGetTexParameteriv>);
    o("glIndexPointer", gl_slots(glIndexPointer), &Win::gl_index_pointer);
    o("glInterleavedArrays", gl_slots(glInterleavedArrays), &Win::gl_interleaved_arrays);
    o("glLightModeliv", gl_slots(glLightModeliv), &Win::gl_parameter<glLightModeliv>);
    o("glLightiv", gl_slots(glLightiv), &Win::gl_parameter<glLightiv>);
    o("glMap1d", gl_slots(glMap1d), &Win::gl_map_points<GLdouble, false>);
    o("glMap1f", gl_slots(glMap1f), &Win::gl_map_points<GLfloat, false>);
    o("glMap2d", gl_slots(glMap2d), &Win::gl_map_points<GLdouble, true>);
    o("glMap2f", gl_slots(glMap2f), &Win::gl_map_points<GLfloat, true>);
    o("glMaterialiv", gl_slots(glMaterialiv), &Win::gl_parameter<glMaterialiv>);
    o("glPixelMapfv", gl_slots(glPixelMapfv), &Win::gl_write_pixel_map<glPixelMapfv>);
    o("glPixelMapuiv", gl_slots(glPixelMapuiv), &Win::gl_write_pixel_map<glPixelMapuiv>);
    o("glPixelMapusv", gl_slots(glPixelMapusv), &Win::gl_write_pixel_map<glPixelMapusv>);
    o("glPolygonStipple", gl_slots(glPolygonStipple), &Win::gl_write_image<glPolygonStipple>);
    o("glPrioritizeTextures", gl_slots(glPrioritizeTextures), &Win::gl_texture_list<glPrioritizeTextures>);
    o("glSelectBuffer", gl_slots(glSelectBuffer), &Win::gl_render_buffer<glSelectBuffer>);
    o("glTexEnviv", gl_slots(glTexEnviv), &Win::gl_parameter<glTexEnviv>);
    o("glTexGendv", gl_slots(glTexGendv), &Win::gl_parameter<glTexGendv>);
    o("glTexGenfv", gl_slots(glTexGenfv), &Win::gl_parameter<glTexGenfv>);
    o("glTexGeniv", gl_slots(glTexGeniv), &Win::gl_parameter<glTexGeniv>);
    o("glTexImage1D", gl_slots(glTexImage1D), &Win::gl_write_image<glTexImage1D>);
    o("glTexParameteriv", gl_slots(glTexParameteriv), &Win::gl_parameter<glTexParameteriv>);
    o("glTexSubImage1D", gl_slots(glTexSubImage1D), &Win::gl_write_image<glTexSubImage1D>);
    o("wglCreateLayerContext",   2, &Win::wgl_create_layer_context);
    o("wglCreateContext",        1, &Win::wgl_create_context);
    o("wglDeleteContext",        1, &Win::wgl_delete_context);
    o("wglMakeCurrent",          2, &Win::wgl_make_current);
    o("wglGetCurrentContext",    0, &Win::wgl_get_current_context);
    o("wglGetCurrentDC",         0, &Win::wgl_get_current_dc);
    o("wglShareLists",           2, &Win::k32_ret_one);
    o("wglCopyContext",          3, &Win::k32_ret_one);
    o("wglSwapBuffers",          1, &Win::gdi_swap_buffers);
    o("wglSwapLayerBuffers",     2, &Win::gdi_swap_buffers);
    o("wglGetProcAddress",       1, &Win::wgl_get_proc_address);
    o("wglUseFontBitmapsA",      4, &Win::k32_ret_one);
    o("wglUseFontOutlinesA",     8, &Win::k32_ret_one);
    o("wglSwapIntervalEXT",      1, &Win::k32_ret_one);
    o("wglGetSwapIntervalEXT",   0, &Win::k32_ret_zero);
    o("wglGetExtensionsStringARB", 1, &Win::wgl_get_extensions_string);
    o("wglGetExtensionsStringEXT", 0, &Win::wgl_get_extensions_string);

    // State & queries
    o("glGetError",         0, &Win::gl_get_error);
    o("glGetString",        1, &Win::gl_get_string);
    o("glEnable",           1, &Win::gl_enable);
    o("glDisable",          1, &Win::gl_disable);
    o("glIsEnabled",        1, &Win::gl_is_enabled);
    o("glGetBooleanv",      2, &Win::gl_get_booleanv);
    o("glGetIntegerv",      2, &Win::gl_get_integerv);
    o("glGetFloatv",        2, &Win::gl_get_floatv);
    o("glGetDoublev",       2, &Win::gl_get_doublev);
    o("glPushAttrib",       1, &Win::gl_push_attrib);
    o("glPopAttrib",        0, &Win::gl_pop_attrib);
    o("glPushClientAttrib", 1, &Win::gl_forward<glPushClientAttrib>);
    o("glPopClientAttrib",  0, &Win::gl_pop_client_attrib);
    o("glFinish",           0, &Win::gl_finish);
    o("glFlush",            0, &Win::gl_flush);
    o("glHint",             2, &Win::gl_hint);

    // Raster / viewport / depth / blend / alpha / stencil / fog
    o("glViewport",         4, &Win::gl_viewport);
    o("glDepthRange",       4, &Win::gl_depth_range); // 2 doubles = 4 slots
    o("glScissor",          4, &Win::gl_scissor);
    o("glClearColor",       4, &Win::gl_clear_color);
    o("glClearDepth",       2, &Win::gl_clear_depth); // 1 double = 2 slots
    o("glClearStencil",     1, &Win::gl_clear_stencil);
    o("glClear",            1, &Win::gl_clear);
    o("glDepthFunc",        1, &Win::gl_depth_func);
    o("glDepthMask",        1, &Win::gl_depth_mask);
    o("glColorMask",        4, &Win::gl_color_mask);
    o("glBlendFunc",        2, &Win::gl_blend_func);
    o("glAlphaFunc",        2, &Win::gl_alpha_func);
    o("glStencilFunc",      3, &Win::gl_stencil_func);
    o("glStencilOp",        3, &Win::gl_stencil_op);
    o("glStencilMask",      1, &Win::gl_stencil_mask);
    o("glCullFace",         1, &Win::gl_cull_face);
    o("glFrontFace",        1, &Win::gl_front_face);
    o("glPolygonMode",      2, &Win::gl_polygon_mode);
    o("glPolygonOffset",    2, &Win::gl_polygon_offset);
    o("glShadeModel",       1, &Win::gl_shade_model);
    o("glLineWidth",        1, &Win::gl_line_width);
    o("glPointSize",        1, &Win::gl_point_size);
    o("glDrawBuffer",       1, &Win::gl_draw_buffer);
    o("glReadBuffer",       1, &Win::gl_read_buffer);
    o("glClipPlane",        2, &Win::gl_clip_plane);
    o("glFogi",             2, &Win::gl_fogi);
    o("glFogf",             2, &Win::gl_fogf);
    o("glFogfv",            2, &Win::gl_fogfv);
    o("glFogiv",            2, &Win::gl_fogiv);

    // Matrix stack
    o("glMatrixMode",       1, &Win::gl_matrix_mode);
    o("glLoadIdentity",     0, &Win::gl_load_identity);
    o("glLoadMatrixf",      1, &Win::gl_load_matrixf);
    o("glLoadMatrixd",      1, &Win::gl_load_matrixd);
    o("glMultMatrixf",      1, &Win::gl_mult_matrixf);
    o("glMultMatrixd",      1, &Win::gl_mult_matrixd);
    o("glPushMatrix",       0, &Win::gl_push_matrix);
    o("glPopMatrix",        0, &Win::gl_pop_matrix);
    o("glTranslatef",       3, &Win::gl_translatef);
    o("glTranslated",       6, &Win::gl_translated);  // 3 doubles = 6 slots
    o("glRotatef",          4, &Win::gl_rotatef);
    o("glRotated",          8, &Win::gl_rotated);     // 4 doubles = 8 slots
    o("glScalef",           3, &Win::gl_scalef);
    o("glScaled",           6, &Win::gl_scaled);      // 3 doubles = 6 slots
    o("glOrtho",           12, &Win::gl_ortho);       // 6 doubles = 12 slots
    o("glFrustum",         12, &Win::gl_frustum);     // 6 doubles = 12 slots

    // Immediate mode
    o("glBegin",            1, &Win::gl_begin);
    o("glEnd",              0, &Win::gl_end);
    o("glVertex2f",         2, &Win::gl_vertex2f);
    o("glVertex2i",         2, &Win::gl_vertex2i);
    o("glVertex2d",         4, &Win::gl_vertex2d);    // 2 doubles = 4 slots
    o("glVertex2fv",        1, &Win::gl_vertex2fv);
    o("glVertex3f",         3, &Win::gl_vertex3f);
    o("glVertex3i",         3, &Win::gl_vertex3i);
    o("glVertex3d",         6, &Win::gl_vertex3d);    // 3 doubles = 6 slots
    o("glVertex3fv",        1, &Win::gl_vertex3fv);
    o("glVertex3dv",        1, &Win::gl_vertex3dv);
    o("glVertex4f",         4, &Win::gl_vertex4f);
    o("glVertex4fv",        1, &Win::gl_vertex4fv);
    o("glColor3f",          3, &Win::gl_color3f);
    o("glColor3ub",         3, &Win::gl_color3ub);
    o("glColor3fv",         1, &Win::gl_color3fv);
    o("glColor3ubv",        1, &Win::gl_color3ubv);
    o("glColor4f",          4, &Win::gl_color4f);
    o("glColor4ub",         4, &Win::gl_color4ub);
    o("glColor4fv",         1, &Win::gl_color4fv);
    o("glColor4ubv",        1, &Win::gl_color4ubv);
    o("glNormal3f",         3, &Win::gl_normal3f);
    o("glNormal3fv",        1, &Win::gl_normal3fv);
    o("glNormal3d",         6, &Win::gl_normal3d);    // 3 doubles = 6 slots
    o("glTexCoord1f",       1, &Win::gl_texcoord1f);
    o("glTexCoord2f",       2, &Win::gl_texcoord2f);
    o("glTexCoord2d",       4, &Win::gl_texcoord2d);  // 2 doubles = 4 slots
    o("glTexCoord2fv",      1, &Win::gl_texcoord2fv);
    o("glTexCoord2dv",      1, &Win::gl_texcoord2dv);
    o("glMultiTexCoord1f", 2, &Win::gl_multitexcoord1f);
    o("glMultiTexCoord1fARB", 2, &Win::gl_multitexcoord1f);
    o("glMultiTexCoord1fv", 2, &Win::gl_multitexcoord1fv);
    o("glMultiTexCoord1fvARB", 2, &Win::gl_multitexcoord1fv);
    o("glMultiTexCoord3f", 4, &Win::gl_multitexcoord3f);
    o("glMultiTexCoord3fARB", 4, &Win::gl_multitexcoord3f);
    o("glMultiTexCoord3fv", 2, &Win::gl_multitexcoord3fv);
    o("glMultiTexCoord3fvARB", 2, &Win::gl_multitexcoord3fv);
    o("glMultiTexCoord4f", 5, &Win::gl_multitexcoord4f);
    o("glMultiTexCoord4fARB", 5, &Win::gl_multitexcoord4f);
    o("glMultiTexCoord4fv", 2, &Win::gl_multitexcoord4fv);
    o("glMultiTexCoord4fvARB", 2, &Win::gl_multitexcoord4fv);
    o("glMultiTexCoord2f",    3, &Win::gl_multitexcoord2f);
    o("glMultiTexCoord2fARB", 3, &Win::gl_multitexcoord2f);
    o("glMultiTexCoord2fv",   2, &Win::gl_multitexcoord2fv);
    o("glMultiTexCoord2fvARB",2, &Win::gl_multitexcoord2fv);
    o("glRectf",            4, &Win::gl_rectf);

    // Vertex arrays & VBOs
    o("glEnableClientState",  1, &Win::gl_enable_client_state);
    o("glDisableClientState", 1, &Win::gl_disable_client_state);
    o("glVertexPointer",      4, &Win::gl_vertex_pointer);
    o("glColorPointer",       4, &Win::gl_color_pointer);
    o("glNormalPointer",      3, &Win::gl_normal_pointer);
    o("glTexCoordPointer",    4, &Win::gl_texcoord_pointer);
    o("glDrawArrays",         3, &Win::gl_draw_arrays);
    o("glDrawElements",       4, &Win::gl_draw_elements);
    o("glArrayElement",       1, &Win::gl_array_element);
    o("glLockArraysEXT",      2, &Win::gl_lock_arrays_ext);
    o("glUnlockArraysEXT",    0, &Win::gl_unlock_arrays_ext);
    o("glGenBuffers",         2, &Win::gl_gen_buffers);
    o("glGenBuffersARB",      2, &Win::gl_gen_buffers);
    o("glDeleteBuffers",      2, &Win::gl_delete_buffers);
    o("glDeleteBuffersARB",   2, &Win::gl_delete_buffers);
    o("glBindBuffer",         2, &Win::gl_bind_buffer);
    o("glBindBufferARB",      2, &Win::gl_bind_buffer);
    o("glBufferData",         4, &Win::gl_buffer_data);
    o("glBufferDataARB",      4, &Win::gl_buffer_data);
    o("glBufferSubData",      4, &Win::gl_buffer_sub_data);
    o("glBufferSubDataARB",   4, &Win::gl_buffer_sub_data);

    // Lighting & materials
    o("glLightf",           3, &Win::gl_lightf);
    o("glLighti",           3, &Win::gl_lighti);
    o("glLightfv",          3, &Win::gl_lightfv);
    o("glLightModelf",      2, &Win::gl_light_modelf);
    o("glLightModeli",      2, &Win::gl_light_modeli);
    o("glLightModelfv",     2, &Win::gl_light_modelfv);
    o("glMaterialf",        3, &Win::gl_materialf);
    o("glMateriali",        3, &Win::gl_materiali);
    o("glMaterialfv",       3, &Win::gl_materialfv);
    o("glColorMaterial",    2, &Win::gl_color_material);

    // Textures & pixels
    o("glGenTextures",          2, &Win::gl_gen_textures);
    o("glDeleteTextures",       2, &Win::gl_delete_textures);
    o("glBindTexture",          2, &Win::gl_bind_texture);
    o("glIsTexture",            1, &Win::gl_is_texture);
    o("glTexImage2D",           9, &Win::gl_tex_image_2d);
    o("glTexSubImage2D",        9, &Win::gl_tex_sub_image_2d);
    o("glCopyTexImage2D",       8, &Win::gl_copy_tex_image_2d);
    o("glCopyTexSubImage2D",    8, &Win::gl_copy_tex_sub_image_2d);
    o("glTexParameteri",        3, &Win::gl_tex_parameteri);
    o("glTexParameterf",        3, &Win::gl_tex_parameterf);
    o("glTexParameterfv",       3, &Win::gl_tex_parameterfv);
    o("glTexEnvi",              3, &Win::gl_tex_envi);
    o("glTexEnvf",              3, &Win::gl_tex_envf);
    o("glTexEnvfv",             3, &Win::gl_tex_envfv);
    o("glPixelStorei",          2, &Win::gl_pixel_storei);
    o("glActiveTexture",        1, &Win::gl_active_texture);
    o("glActiveTextureARB",     1, &Win::gl_active_texture);
    o("glClientActiveTexture",  1, &Win::gl_client_active_texture);
    o("glClientActiveTextureARB", 1, &Win::gl_client_active_texture);
    o("glReadPixels",           7, &Win::gl_read_pixels);
    o("glDrawPixels",           5, &Win::gl_draw_pixels);
    o("glRasterPos2i",          2, &Win::gl_raster_pos2i);
    o("glRasterPos2f",          2, &Win::gl_raster_pos2f);

    // Display lists
    o("glGenLists",    1, &Win::gl_gen_lists);
    o("glDeleteLists", 2, &Win::gl_delete_lists);
    o("glNewList",     2, &Win::gl_new_list);
    o("glEndList",     0, &Win::gl_end_list);
    o("glCallList",    1, &Win::gl_call_list);
    o("glCallLists",   3, &Win::gl_call_lists);
    o("glListBase",    1, &Win::gl_list_base);

    // glu32.dll helpers
    auto u = [&](const char* name, uint8_t slots, ApiFn fn) { register_api("glu32.dll", name, 0, slots, fn); };
    u("gluPerspective",    8, &Win::glu_perspective);    // 4 doubles = 8 slots
    u("gluLookAt",        18, &Win::glu_look_at);        // 9 doubles = 18 slots
    u("gluOrtho2D",        8, &Win::glu_ortho2d);        // 4 doubles = 8 slots
    u("gluBuild2DMipmaps", 7, &Win::glu_build_2d_mipmaps);
    u("gluErrorString",    1, &Win::glu_error_string);
}

// ============================================================================
// GDI32 PixelFormat & WGL handlers
// ============================================================================

uint32_t Win::gdi_choose_pixel_format(Machine&, abi::x86::VmRegs&) { return 1u; }
uint32_t Win::gdi_set_pixel_format(Machine&, abi::x86::VmRegs&) { return 1u; }

uint32_t Win::gdi_describe_pixel_format(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t nbytes = arg(regs, 2);
    const uint32_t pfd = arg(regs, 3);
    if (pfd && nbytes >= 40u && gptr(pfd, 40u)) {
        memset(gptr(pfd, 40u), 0, 40u);
        wr16(pfd + 0u, 40u);   // nSize
        wr16(pfd + 2u, 1u);    // nVersion
        wr32(pfd + 4u, 0x00000025u); // PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER
        wr8(pfd + 8u, 0u);     // PFD_TYPE_RGBA
        wr8(pfd + 9u, 32u);    // cColorBits
        wr8(pfd + 10u, 8u); wr8(pfd + 11u, 16u); // R
        wr8(pfd + 12u, 8u); wr8(pfd + 13u, 8u);  // G
        wr8(pfd + 14u, 8u); wr8(pfd + 15u, 0u);  // B
        wr8(pfd + 16u, 8u); wr8(pfd + 17u, 24u); // A
        wr8(pfd + 23u, 24u);   // cDepthBits
        wr8(pfd + 24u, 8u);    // cStencilBits
    }
    return 1u; // max pixel format index
}

uint32_t Win::gdi_swap_buffers(Machine&, abi::x86::VmRegs&) {
    if (_gl_active) {
        gl_ring_flush();
        glSwapBuffers(false);
    }
    pump_window_events();
    mix_dsound_audio();
    return 1u;
}

uint32_t Win::wgl_create_context(Machine&, abi::x86::VmRegs& regs) {
    HandleObj obj;
    obj.kind = HandleKind::kGlContext;
    obj.aux0 = arg(regs, 0); // hdc
    return alloc_handle(std::move(obj));
}

uint32_t Win::wgl_delete_context(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t h = arg(regs, 0);
    if (!get_handle(h, HandleKind::kGlContext)) return 0u;
    if (_gl_current_hglrc == h) {
        _gl_current_hglrc = 0u;
        _gl_current_hdc = 0u;
        destroy_gl_context();
    }
    close_handle(h);
    return 1u;
}

uint32_t Win::wgl_make_current(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hdc = arg(regs, 0);
    const uint32_t hglrc = arg(regs, 1);
    if (_gl_active) gl_ring_flush();
    if (!hglrc) {
        _gl_current_hglrc = 0u;
        _gl_current_hdc = 0u;
        return 1u;
    }
    if (!get_handle(hglrc, HandleKind::kGlContext)) return 0u;
    uint32_t w = _dd_width ? _dd_width : 640u;
    uint32_t h = _dd_height ? _dd_height : 480u;
    if (HandleObj* dc = get_handle(hdc, HandleKind::kDc); dc && dc->aux0) {
        if (HandleObj* wo = get_handle(dc->aux0, HandleKind::kWindow); wo && wo->wnd) {
            if (wo->wnd->w >= 64) w = static_cast<uint32_t>(wo->wnd->w);
            if (wo->wnd->h >= 64) h = static_cast<uint32_t>(wo->wnd->h);
            if (!wo->wnd->title.empty()) _gl_title = wo->wnd->title;
        }
    } else if (_main_hwnd) {
        if (HandleObj* wo = get_handle(_main_hwnd, HandleKind::kWindow); wo && wo->wnd) {
            if (wo->wnd->w >= 64) w = static_cast<uint32_t>(wo->wnd->w);
            if (wo->wnd->h >= 64) h = static_cast<uint32_t>(wo->wnd->h);
            if (!wo->wnd->title.empty()) _gl_title = wo->wnd->title;
        }
    }
    if (!ensure_gl_context(w, h)) return 0u;
    _gl_current_hglrc = hglrc;
    _gl_current_hdc = hdc;
    return 1u;
}

uint32_t Win::wgl_get_current_context(Machine&, abi::x86::VmRegs&) { return _gl_current_hglrc; }
uint32_t Win::wgl_get_current_dc(Machine&, abi::x86::VmRegs&) { return _gl_current_hdc; }

uint32_t Win::wgl_get_proc_address(Machine&, abi::x86::VmRegs& regs) {
    const std::string name = read_cstr(arg(regs, 0), 256u);
    if (name.empty()) return 0u;
    return resolve_api("opengl32.dll", name, 0, false);
}

uint32_t Win::wgl_get_extensions_string(Machine&, abi::x86::VmRegs&) {
    if (!_wgl_ext_va) {
        const std::string ext = "WGL_EXT_swap_control WGL_ARB_extensions_string";
        _wgl_ext_va = heap_alloc(static_cast<uint32_t>(ext.size() + 1u), true);
        if (_wgl_ext_va) write_cstr(_wgl_ext_va, static_cast<uint32_t>(ext.size() + 1u), ext);
    }
    return _wgl_ext_va;
}

// ============================================================================
// OpenGL 1.x/2.x forwarding to krnl libGL (with 256 KiB immediate-mode ring)
// ============================================================================

uint32_t Win::gl_get_error(Machine&, abi::x86::VmRegs&) {
    if (!_gl_active) return GL_NO_ERROR;
    gl_ring_flush();
    const GLenum error = glGetError();
    if (error != GL_NO_ERROR || !_gl_bad_address) return error;
    _gl_bad_address = false;
    return GL_INVALID_OPERATION;
}

uint32_t Win::gl_get_string(Machine&, abi::x86::VmRegs& regs) {
    const GLenum name = arg(regs, 0);
    const auto it = _gl_string_cache.find(name);
    if (it != _gl_string_cache.end()) return it->second;
    if (_gl_active) gl_ring_flush();
    const char* s = _gl_active ? reinterpret_cast<const char*>(glGetString(name)) : nullptr;
    std::string str = s ? std::string(s) : "";
    if (name == GL_EXTENSIONS && legacy_gl_exports()) {
        // Legacy clients use small fixed buffers. Only expose extensions
        // supported by both the host and the Win32 bridge.
        std::string filtered;
        for (size_t pos = 0; pos < str.size();) {
            const size_t end = str.find(' ', pos);
            const auto token = str.substr(pos, end - pos);
            if (token == "GL_EXT_bgra" || token == "GL_ARB_multitexture" || token == "GL_EXT_compiled_vertex_array") {
                if (!filtered.empty()) filtered += " ";
                filtered += token;
            }
            if (end == std::string::npos) break;
            pos = end + 1;
        }
        str = filtered;
    } else if (name == GL_EXTENSIONS) {
        if (str.find("GL_ARB_multitexture") == std::string::npos) str += " GL_ARB_multitexture";
        if (str.find("GL_EXT_compiled_vertex_array") == std::string::npos) str += " GL_EXT_compiled_vertex_array";
        constexpr const char* kBuffers = "GL_ARB_vertex_buffer_object";
        if (const size_t at = str.find(kBuffers); kGlSwap && at != std::string::npos) str.erase(at, strlen(kBuffers));
    } else if (kGlSwap && name == GL_VERSION) {
        str = "1.4 krnl"; // the last one without buffer objects
    } else if (str.empty()) {
        if (name == GL_VENDOR) str = "krnl";
        else if (name == GL_RENDERER) str = _gl_active ? glGetDriverName() : "krnl libGL";
        else if (name == GL_VERSION) str = "1.5 krnl";
    }
    const uint32_t va = heap_alloc(static_cast<uint32_t>(str.size() + 1u), true);
    if (!va) return 0u;
    write_cstr(va, static_cast<uint32_t>(str.size() + 1u), str);
    _gl_string_cache[name] = va;
    return va;
}

uint32_t Win::gl_enable(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glEnable(arg(regs, 0)); } return 0u; }
uint32_t Win::gl_disable(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glDisable(arg(regs, 0)); } return 0u; }
uint32_t Win::gl_is_enabled(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0u;
    gl_ring_flush();
    return glIsEnabled(arg(regs, 0));
}

uint32_t Win::gl_get_booleanv(Machine&, abi::x86::VmRegs& regs) {
    const GLenum pname = arg(regs, 0);
    const uint32_t dst = arg(regs, 1);
    const uint32_t n = gl_get_count(pname);
    if (_gl_active && dst && n <= 64u) {
        if (uint8_t* p = gptr(dst, n)) {
            gl_ring_flush();
            GLboolean tmp[64]{};
            glGetBooleanv(pname, tmp);
            memcpy(p, tmp, n);
        }
    }
    return 0u;
}
uint32_t Win::gl_get_integerv(Machine&, abi::x86::VmRegs& regs) {
    const GLenum pname = arg(regs, 0);
    const uint32_t dst = arg(regs, 1);
    const uint32_t n = gl_get_count(pname);
    if (_gl_active && dst && n <= 64u && gptr(dst, n * 4u)) {
        gl_ring_flush();
        GLint tmp[64]{};
        glGetIntegerv(pname, tmp);
        Vm::store(gptr(dst, n * 4u), tmp, n);
    }
    return 0u;
}
uint32_t Win::gl_get_floatv(Machine&, abi::x86::VmRegs& regs) {
    const GLenum pname = arg(regs, 0);
    const uint32_t dst = arg(regs, 1);
    const uint32_t n = gl_get_count(pname);
    if (_gl_active && dst && n <= 64u && gptr(dst, n * 4u)) {
        gl_ring_flush();
        GLfloat tmp[64]{};
        glGetFloatv(pname, tmp);
        Vm::store(gptr(dst, n * 4u), tmp, n);
    }
    return 0u;
}
uint32_t Win::gl_get_doublev(Machine&, abi::x86::VmRegs& regs) {
    const GLenum pname = arg(regs, 0);
    const uint32_t dst = arg(regs, 1);
    const uint32_t n = gl_get_count(pname);
    if (_gl_active && dst && n <= 64u && gptr(dst, n * 8u)) {
        gl_ring_flush();
        GLdouble tmp[64]{};
        glGetDoublev(pname, tmp);
        Vm::store(gptr(dst, n * 8u), tmp, n);
    }
    return 0u;
}

uint32_t Win::gl_push_attrib(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glPushAttrib(arg(regs, 0)); } return 0u; }
uint32_t Win::gl_pop_attrib(Machine&, abi::x86::VmRegs&) { if (_gl_active) { gl_ring_flush(); glPopAttrib(); } return 0u; }
uint32_t Win::gl_finish(Machine&, abi::x86::VmRegs&) { if (_gl_active) { gl_ring_flush(); glFinish(); } return 0u; }
uint32_t Win::gl_flush(Machine&, abi::x86::VmRegs&) { if (_gl_active) { gl_ring_flush(); glFlush(); } return 0u; }
uint32_t Win::gl_hint(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glHint(arg(regs, 0), arg(regs, 1)); } return 0u; }

uint32_t Win::gl_viewport(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) {
        gl_ring_flush();
        glViewport(static_cast<GLint>(arg(regs, 0)), static_cast<GLint>(arg(regs, 1)),
                   static_cast<GLsizei>(arg(regs, 2)), static_cast<GLsizei>(arg(regs, 3)));
    }
    return 0u;
}
uint32_t Win::gl_depth_range(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glDepthRange(darg(*this, regs, 0), darg(*this, regs, 2)); }
    return 0u;
}
uint32_t Win::gl_scissor(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) {
        gl_ring_flush();
        glScissor(static_cast<GLint>(arg(regs, 0)), static_cast<GLint>(arg(regs, 1)),
                  static_cast<GLsizei>(arg(regs, 2)), static_cast<GLsizei>(arg(regs, 3)));
    }
    return 0u;
}
uint32_t Win::gl_clear_color(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glClearColor(farg(*this, regs, 0), farg(*this, regs, 1), farg(*this, regs, 2), farg(*this, regs, 3)); }
    return 0u;
}
uint32_t Win::gl_clear_depth(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glClearDepth(darg(*this, regs, 0)); }
    return 0u;
}
uint32_t Win::gl_clear_stencil(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glClearStencil(static_cast<GLint>(arg(regs, 0))); }
    return 0u;
}
uint32_t Win::gl_clear(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glClear(arg(regs, 0)); }
    return 0u;
}
uint32_t Win::gl_depth_func(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glDepthFunc(arg(regs, 0)); } return 0u; }
uint32_t Win::gl_depth_mask(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glDepthMask(static_cast<GLboolean>(arg(regs, 0))); } return 0u; }
uint32_t Win::gl_color_mask(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) {
        gl_ring_flush();
        glColorMask(static_cast<GLboolean>(arg(regs, 0)), static_cast<GLboolean>(arg(regs, 1)),
                    static_cast<GLboolean>(arg(regs, 2)), static_cast<GLboolean>(arg(regs, 3)));
    }
    return 0u;
}
uint32_t Win::gl_blend_func(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glBlendFunc(arg(regs, 0), arg(regs, 1)); } return 0u; }
uint32_t Win::gl_alpha_func(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glAlphaFunc(arg(regs, 0), farg(*this, regs, 1)); } return 0u; }
uint32_t Win::gl_stencil_func(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glStencilFunc(arg(regs, 0), static_cast<GLint>(arg(regs, 1)), arg(regs, 2)); }
    return 0u;
}
uint32_t Win::gl_stencil_op(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glStencilOp(arg(regs, 0), arg(regs, 1), arg(regs, 2)); }
    return 0u;
}
uint32_t Win::gl_stencil_mask(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glStencilMask(arg(regs, 0)); } return 0u; }
uint32_t Win::gl_cull_face(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glCullFace(arg(regs, 0)); } return 0u; }
uint32_t Win::gl_front_face(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glFrontFace(arg(regs, 0)); } return 0u; }
uint32_t Win::gl_polygon_mode(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glPolygonMode(arg(regs, 0), arg(regs, 1)); } return 0u; }
uint32_t Win::gl_polygon_offset(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glPolygonOffset(farg(*this, regs, 0), farg(*this, regs, 1)); }
    return 0u;
}
uint32_t Win::gl_shade_model(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glShadeModel(arg(regs, 0)); } return 0u; }
uint32_t Win::gl_line_width(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glLineWidth(farg(*this, regs, 0)); } return 0u; }
uint32_t Win::gl_point_size(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glPointSize(farg(*this, regs, 0)); } return 0u; }
uint32_t Win::gl_draw_buffer(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glDrawBuffer(arg(regs, 0)); } return 0u; }
uint32_t Win::gl_read_buffer(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glReadBuffer(arg(regs, 0)); } return 0u; }
uint32_t Win::gl_clip_plane(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) if (const uint8_t* p = gptr(arg(regs, 1), 32u)) {
        gl_ring_flush();
        GLdouble eq[4]; Vm::load(eq, p, 4); glClipPlane(arg(regs, 0), eq);
    }
    return 0u;
}
uint32_t Win::gl_fogi(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glFogi(arg(regs, 0), static_cast<GLint>(arg(regs, 1))); } return 0u; }
uint32_t Win::gl_fogf(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glFogf(arg(regs, 0), farg(*this, regs, 1)); } return 0u; }
uint32_t Win::gl_fogfv(Machine&, abi::x86::VmRegs& regs) {
    const GLenum p = arg(regs, 0);
    const uint32_t n = (p == GL_FOG_COLOR) ? 4u : 1u;
    if (_gl_active) if (const uint8_t* ptr = gptr(arg(regs, 1), n * 4u)) {
        gl_ring_flush();
        GLfloat v[4]{}; Vm::load(v, ptr, n); glFogfv(p, v);
    }
    return 0u;
}
uint32_t Win::gl_fogiv(Machine&, abi::x86::VmRegs& regs) {
    const GLenum p = arg(regs, 0);
    const uint32_t n = (p == GL_FOG_COLOR) ? 4u : 1u;
    if (_gl_active) if (const uint8_t* ptr = gptr(arg(regs, 1), n * 4u)) {
        gl_ring_flush();
        GLint v[4]{}; Vm::load(v, ptr, n); glFogiv(p, v);
    }
    return 0u;
}

uint32_t Win::gl_matrix_mode(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glMatrixMode(arg(regs, 0)); } return 0u; }
uint32_t Win::gl_load_identity(Machine&, abi::x86::VmRegs&) { if (_gl_active) { gl_ring_flush(); glLoadIdentity(); } return 0u; }
uint32_t Win::gl_load_matrixf(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) if (const uint8_t* p = gptr(arg(regs, 0), 64u)) {
        gl_ring_flush();
        GLfloat m[16]; Vm::load(m, p, 16); glLoadMatrixf(m);
    }
    return 0u;
}
uint32_t Win::gl_load_matrixd(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) if (const uint8_t* p = gptr(arg(regs, 0), 128u)) {
        gl_ring_flush();
        GLdouble m[16]; Vm::load(m, p, 16); glLoadMatrixd(m);
    }
    return 0u;
}
uint32_t Win::gl_mult_matrixf(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) if (const uint8_t* p = gptr(arg(regs, 0), 64u)) {
        gl_ring_flush();
        GLfloat m[16]; Vm::load(m, p, 16); glMultMatrixf(m);
    }
    return 0u;
}
uint32_t Win::gl_mult_matrixd(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) if (const uint8_t* p = gptr(arg(regs, 0), 128u)) {
        gl_ring_flush();
        GLdouble m[16]; Vm::load(m, p, 16); glMultMatrixd(m);
    }
    return 0u;
}
uint32_t Win::gl_push_matrix(Machine&, abi::x86::VmRegs&) { if (_gl_active) { gl_ring_flush(); glPushMatrix(); } return 0u; }
uint32_t Win::gl_pop_matrix(Machine&, abi::x86::VmRegs&) { if (_gl_active) { gl_ring_flush(); glPopMatrix(); } return 0u; }
uint32_t Win::gl_translatef(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glTranslatef(farg(*this, regs, 0), farg(*this, regs, 1), farg(*this, regs, 2)); }
    return 0u;
}
uint32_t Win::gl_translated(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glTranslated(darg(*this, regs, 0), darg(*this, regs, 2), darg(*this, regs, 4)); }
    return 0u;
}
uint32_t Win::gl_rotatef(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glRotatef(farg(*this, regs, 0), farg(*this, regs, 1), farg(*this, regs, 2), farg(*this, regs, 3)); }
    return 0u;
}
uint32_t Win::gl_rotated(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glRotated(darg(*this, regs, 0), darg(*this, regs, 2), darg(*this, regs, 4), darg(*this, regs, 6)); }
    return 0u;
}
uint32_t Win::gl_scalef(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glScalef(farg(*this, regs, 0), farg(*this, regs, 1), farg(*this, regs, 2)); }
    return 0u;
}
uint32_t Win::gl_scaled(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glScaled(darg(*this, regs, 0), darg(*this, regs, 2), darg(*this, regs, 4)); }
    return 0u;
}
uint32_t Win::gl_ortho(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) {
        gl_ring_flush();
        glOrtho(darg(*this, regs, 0), darg(*this, regs, 2), darg(*this, regs, 4),
                darg(*this, regs, 6), darg(*this, regs, 8), darg(*this, regs, 10));
    }
    return 0u;
}
uint32_t Win::gl_frustum(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) {
        gl_ring_flush();
        glFrustum(darg(*this, regs, 0), darg(*this, regs, 2), darg(*this, regs, 4),
                  darg(*this, regs, 6), darg(*this, regs, 8), darg(*this, regs, 10));
    }
    return 0u;
}

// Immediate-mode calls batched into the 256 KiB flat GlCmdRing
uint32_t Win::gl_begin(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) gl_ring().push2(GlCmdRing::kBegin, arg(regs, 0));
    return 0u;
}
uint32_t Win::gl_end(Machine&, abi::x86::VmRegs&) {
    if (_gl_active) gl_ring().push1(GlCmdRing::kEnd);
    return 0u;
}
uint32_t Win::gl_vertex2f(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) gl_ring().push3(GlCmdRing::kVertex2f, arg(regs, 0), arg(regs, 1));
    return 0u;
}
uint32_t Win::gl_vertex2i(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) gl_ring().push3(GlCmdRing::kVertex2f,
                                    f2u(static_cast<float>(static_cast<GLint>(arg(regs, 0)))),
                                    f2u(static_cast<float>(static_cast<GLint>(arg(regs, 1)))));
    return 0u;
}
uint32_t Win::gl_vertex2d(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) gl_ring().push3(GlCmdRing::kVertex2f,
                                    f2u(static_cast<float>(darg(*this, regs, 0))),
                                    f2u(static_cast<float>(darg(*this, regs, 2))));
    return 0u;
}
uint32_t Win::gl_vertex2fv(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) if (const uint8_t* p = gptr(arg(regs, 0), 8u)) {
        uint32_t v[2]; Vm::load(v, p, 2);
        gl_ring().push3(GlCmdRing::kVertex2f, v[0], v[1]);
    }
    return 0u;
}
uint32_t Win::gl_vertex3f(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) gl_ring().push4(GlCmdRing::kVertex3f, arg(regs, 0), arg(regs, 1), arg(regs, 2));
    return 0u;
}
uint32_t Win::gl_vertex3i(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) gl_ring().push4(GlCmdRing::kVertex3f,
                                    f2u(static_cast<float>(static_cast<GLint>(arg(regs, 0)))),
                                    f2u(static_cast<float>(static_cast<GLint>(arg(regs, 1)))),
                                    f2u(static_cast<float>(static_cast<GLint>(arg(regs, 2)))));
    return 0u;
}
uint32_t Win::gl_vertex3d(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) gl_ring().push4(GlCmdRing::kVertex3f,
                                    f2u(static_cast<float>(darg(*this, regs, 0))),
                                    f2u(static_cast<float>(darg(*this, regs, 2))),
                                    f2u(static_cast<float>(darg(*this, regs, 4))));
    return 0u;
}
uint32_t Win::gl_vertex3fv(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) if (const uint8_t* p = gptr(arg(regs, 0), 12u)) {
        uint32_t v[3]; Vm::load(v, p, 3);
        gl_ring().push4(GlCmdRing::kVertex3f, v[0], v[1], v[2]);
    }
    return 0u;
}
uint32_t Win::gl_vertex3dv(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) if (const uint8_t* p = gptr(arg(regs, 0), 24u)) {
        GLdouble v[3]; Vm::load(v, p, 3);
        gl_ring().push4(GlCmdRing::kVertex3f,
                        f2u(static_cast<float>(v[0])), f2u(static_cast<float>(v[1])), f2u(static_cast<float>(v[2])));
    }
    return 0u;
}
uint32_t Win::gl_vertex4f(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) gl_ring().push5(GlCmdRing::kVertex4f, arg(regs, 0), arg(regs, 1), arg(regs, 2), arg(regs, 3));
    return 0u;
}
uint32_t Win::gl_vertex4fv(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) if (const uint8_t* p = gptr(arg(regs, 0), 16u)) {
        uint32_t v[4]; Vm::load(v, p, 4);
        gl_ring().push5(GlCmdRing::kVertex4f, v[0], v[1], v[2], v[3]);
    }
    return 0u;
}
uint32_t Win::gl_color3f(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) gl_ring().push4(GlCmdRing::kColor3f, arg(regs, 0), arg(regs, 1), arg(regs, 2));
    return 0u;
}
uint32_t Win::gl_color3ub(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) {
        const uint32_t c = (arg(regs, 0) & 0xFFu) | ((arg(regs, 1) & 0xFFu) << 8) | ((arg(regs, 2) & 0xFFu) << 16);
        gl_ring().push2(GlCmdRing::kColor3ub, c);
    }
    return 0u;
}
uint32_t Win::gl_color3fv(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) if (const uint8_t* p = gptr(arg(regs, 0), 12u)) {
        uint32_t v[3]; Vm::load(v, p, 3);
        gl_ring().push4(GlCmdRing::kColor3f, v[0], v[1], v[2]);
    }
    return 0u;
}
uint32_t Win::gl_color3ubv(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) if (const uint8_t* p = gptr(arg(regs, 0), 3u)) {
        const uint32_t c = uint32_t{p[0]} | (uint32_t{p[1]} << 8) | (uint32_t{p[2]} << 16);
        gl_ring().push2(GlCmdRing::kColor3ub, c);
    }
    return 0u;
}
uint32_t Win::gl_color4f(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) gl_ring().push5(GlCmdRing::kColor4f, arg(regs, 0), arg(regs, 1), arg(regs, 2), arg(regs, 3));
    return 0u;
}
uint32_t Win::gl_color4ub(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) {
        const uint32_t c = (arg(regs, 0) & 0xFFu) | ((arg(regs, 1) & 0xFFu) << 8) |
                           ((arg(regs, 2) & 0xFFu) << 16) | ((arg(regs, 3) & 0xFFu) << 24);
        gl_ring().push2(GlCmdRing::kColor4ub, c);
    }
    return 0u;
}
uint32_t Win::gl_color4fv(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) if (const uint8_t* p = gptr(arg(regs, 0), 16u)) {
        uint32_t v[4]; Vm::load(v, p, 4);
        gl_ring().push5(GlCmdRing::kColor4f, v[0], v[1], v[2], v[3]);
    }
    return 0u;
}
uint32_t Win::gl_color4ubv(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) if (const uint8_t* p = gptr(arg(regs, 0), 4u)) {
        gl_ring().push2(GlCmdRing::kColor4ub, Vm::load<uint32_t>(p));
    }
    return 0u;
}
uint32_t Win::gl_normal3f(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) gl_ring().push4(GlCmdRing::kNormal3f, arg(regs, 0), arg(regs, 1), arg(regs, 2));
    return 0u;
}
uint32_t Win::gl_normal3fv(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) if (const uint8_t* p = gptr(arg(regs, 0), 12u)) {
        uint32_t v[3]; Vm::load(v, p, 3);
        gl_ring().push4(GlCmdRing::kNormal3f, v[0], v[1], v[2]);
    }
    return 0u;
}
uint32_t Win::gl_normal3d(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) gl_ring().push4(GlCmdRing::kNormal3f,
                                    f2u(static_cast<float>(darg(*this, regs, 0))),
                                    f2u(static_cast<float>(darg(*this, regs, 2))),
                                    f2u(static_cast<float>(darg(*this, regs, 4))));
    return 0u;
}
uint32_t Win::gl_texcoord1f(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) gl_ring().push2(GlCmdRing::kTexCoord1f, arg(regs, 0));
    return 0u;
}
uint32_t Win::gl_texcoord2f(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) gl_ring().push3(GlCmdRing::kTexCoord2f, arg(regs, 0), arg(regs, 1));
    return 0u;
}
uint32_t Win::gl_texcoord2d(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) gl_ring().push3(GlCmdRing::kTexCoord2f,
                                    f2u(static_cast<float>(darg(*this, regs, 0))),
                                    f2u(static_cast<float>(darg(*this, regs, 2))));
    return 0u;
}
uint32_t Win::gl_texcoord2fv(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) if (const uint8_t* p = gptr(arg(regs, 0), 8u)) {
        uint32_t v[2]; Vm::load(v, p, 2);
        gl_ring().push3(GlCmdRing::kTexCoord2f, v[0], v[1]);
    }
    return 0u;
}
uint32_t Win::gl_texcoord2dv(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) if (const uint8_t* p = gptr(arg(regs, 0), 16u)) {
        GLdouble v[2]; Vm::load(v, p, 2);
        gl_ring().push3(GlCmdRing::kTexCoord2f, f2u(static_cast<float>(v[0])), f2u(static_cast<float>(v[1])));
    }
    return 0u;
}
uint32_t Win::gl_multitexcoord1f(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    glMultiTexCoord1f(arg(regs, 0), u2f(arg(regs, 1)));
    return 0;
}
uint32_t Win::gl_multitexcoord1fv(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    const auto* p = gptr(arg(regs, 1), 4u);
    if (!p) return 0;
    GLfloat v[1];
    memcpy(v, p, sizeof(v));
    gl_ring_flush();
    glMultiTexCoord1fv(arg(regs, 0), v);
    return 0;
}
uint32_t Win::gl_multitexcoord3f(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    glMultiTexCoord3f(arg(regs, 0), u2f(arg(regs, 1)), u2f(arg(regs, 2)), u2f(arg(regs, 3)));
    return 0;
}
uint32_t Win::gl_multitexcoord3fv(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    const auto* p = gptr(arg(regs, 1), 12u);
    if (!p) return 0;
    GLfloat v[3];
    memcpy(v, p, sizeof(v));
    gl_ring_flush();
    glMultiTexCoord3fv(arg(regs, 0), v);
    return 0;
}
uint32_t Win::gl_multitexcoord4f(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    glMultiTexCoord4f(arg(regs, 0), u2f(arg(regs, 1)), u2f(arg(regs, 2)), u2f(arg(regs, 3)), u2f(arg(regs, 4)));
    return 0;
}
uint32_t Win::gl_multitexcoord4fv(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    const auto* p = gptr(arg(regs, 1), 16u);
    if (!p) return 0;
    GLfloat v[4];
    memcpy(v, p, sizeof(v));
    gl_ring_flush();
    glMultiTexCoord4fv(arg(regs, 0), v);
    return 0;
}
uint32_t Win::gl_multitexcoord2f(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) gl_ring().push4(GlCmdRing::kMultiTexCoord2f, arg(regs, 0), arg(regs, 1), arg(regs, 2));
    return 0u;
}
uint32_t Win::gl_multitexcoord2fv(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) if (const uint8_t* p = gptr(arg(regs, 1), 8u)) {
        uint32_t v[2]; Vm::load(v, p, 2);
        gl_ring().push4(GlCmdRing::kMultiTexCoord2f, arg(regs, 0), v[0], v[1]);
    }
    return 0u;
}
uint32_t Win::gl_rectf(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) gl_ring().push5(GlCmdRing::kRectf, arg(regs, 0), arg(regs, 1), arg(regs, 2), arg(regs, 3));
    return 0u;
}

namespace {

static uint32_t gl_type_bytes(GLenum type) {
    switch (type) {
    case GL_BYTE:
    case GL_UNSIGNED_BYTE: return 1u;
    case GL_SHORT:
    case GL_UNSIGNED_SHORT: return 2u;
    case GL_INT:
    case GL_UNSIGNED_INT:
    case GL_FLOAT: return 4u;
    case GL_DOUBLE: return 8u;
    case 0x1407 /* GL_2_BYTES */: return 2u;
    case 0x1408 /* GL_3_BYTES */: return 3u;
    case 0x1409 /* GL_4_BYTES */: return 4u;
    default: return 0u;
    }
}

static uint64_t gl_image_bytes(GLsizei w, GLsizei h, GLenum format, GLenum type, uint32_t align,
                               uint32_t row_len, uint32_t skip_rows, uint32_t skip_pixels) {
    if (w <= 0 || h <= 0 || w > 16384 || h > 16384) return 0u;
    if (skip_rows > 65536u || skip_pixels > 65536u) return 0u;
    uint32_t bpp = 0u;
    switch (type) {
    case 0x8032 /* GL_UNSIGNED_BYTE_3_3_2 */:
    case 0x8362 /* GL_UNSIGNED_BYTE_2_3_3_REV */: bpp = 1u; break;
    case 0x8363 /* GL_UNSIGNED_SHORT_5_6_5 */:
    case 0x8364 /* GL_UNSIGNED_SHORT_5_6_5_REV */:
    case 0x8033 /* GL_UNSIGNED_SHORT_4_4_4_4 */:
    case 0x8365 /* GL_UNSIGNED_SHORT_4_4_4_4_REV */:
    case 0x8034 /* GL_UNSIGNED_SHORT_5_5_5_1 */:
    case 0x8366 /* GL_UNSIGNED_SHORT_1_5_5_5_REV */: bpp = 2u; break;
    case 0x8035 /* GL_UNSIGNED_INT_8_8_8_8 */:
    case 0x8367 /* GL_UNSIGNED_INT_8_8_8_8_REV */:
    case 0x8036 /* GL_UNSIGNED_INT_10_10_10_2 */:
    case 0x8368 /* GL_UNSIGNED_INT_2_10_10_10_REV */: bpp = 4u; break;
    default: {
        uint32_t comps = 0u;
        switch (format) {
        case GL_RED: case GL_GREEN: case GL_BLUE: case GL_ALPHA:
        case GL_LUMINANCE: case GL_DEPTH_COMPONENT: case GL_STENCIL_INDEX:
        case 0x1900 /* GL_COLOR_INDEX */: comps = 1u; break;
        case GL_LUMINANCE_ALPHA: comps = 2u; break;
        case GL_RGB: case 0x80E0 /* GL_BGR */: comps = 3u; break;
        case GL_RGBA: case 0x80E1 /* GL_BGRA */: comps = 4u; break;
        default: return 0u;
        }
        const uint32_t tb = gl_type_bytes(type);
        if (!tb) return 0u;
        bpp = comps * tb;
        break;
    }
    }
    const uint32_t eff_align = (align == 1u || align == 2u || align == 4u || align == 8u) ? align : 4u;
    const uint64_t row_px = row_len > 0u ? row_len : static_cast<uint64_t>(w);
    if (row_px < static_cast<uint64_t>(w) || row_px > 65536ull) return 0u;
    const uint64_t raw_row = row_px * bpp;
    const uint64_t stride = (raw_row + eff_align - 1ull) & ~static_cast<uint64_t>(eff_align - 1u);
    const uint64_t total_rows = static_cast<uint64_t>(skip_rows) + static_cast<uint64_t>(h);
    const uint64_t skip_px_bytes = static_cast<uint64_t>(skip_pixels) * bpp;
    const uint64_t last_row = static_cast<uint64_t>(w) * bpp;
    const uint64_t tail = skip_px_bytes + last_row;
    const uint64_t body = (total_rows - 1ull) * stride;
    const uint64_t eff_tail = tail > stride ? tail : stride;
    return body + eff_tail;
}

static bool gl_array_slot(GLenum cap, uint32_t& idx) {
    if (cap == GL_VERTEX_ARRAY) { idx = 0u; return true; }
    if (cap == GL_COLOR_ARRAY) { idx = 1u; return true; }
    if (cap == GL_NORMAL_ARRAY) { idx = 2u; return true; }
    if (cap == GL_INDEX_ARRAY) { idx = 3u; return true; }
    if (cap == GL_EDGE_FLAG_ARRAY) { idx = 4u; return true; }
    return false;
}

// n numbers of a guest's array; integers of colors and normals (unit) stand for -1 to 1 or 0 to 1
static void gl_fetch(const uint8_t* p, GLenum type, uint32_t n, bool unit, GLfloat* out) {
    auto as = [&](auto zero) {
        using T = decltype(zero);
        for (uint32_t i = 0; i < n; ++i) {
            const double v = static_cast<double>(Vm::load<T>(p + i * sizeof(T)));
            if constexpr (std::is_integral_v<T>) {
                const double most = static_cast<double>((uint64_t{1} << (8u * sizeof(T))) - 1u);
                out[i] = static_cast<GLfloat>(!unit ? v : std::is_signed_v<T> ? (2.0 * v + 1.0) / most : v / most);
            } else out[i] = static_cast<GLfloat>(v);
        }
    };
    switch (type) {
    case GL_BYTE: return as(int8_t{});
    case GL_UNSIGNED_BYTE: return as(uint8_t{});
    case GL_SHORT: return as(int16_t{});
    case GL_UNSIGNED_SHORT: return as(uint16_t{});
    case GL_INT: return as(int32_t{});
    case GL_UNSIGNED_INT: return as(uint32_t{});
    case GL_FLOAT: return as(float{});
    case GL_DOUBLE: return as(double{});
    }
}

static bool gl_valid_vtx_type(GLenum ty) {
    return ty == GL_SHORT || ty == GL_INT || ty == GL_FLOAT || ty == GL_DOUBLE;
}

static bool gl_valid_nrm_type(GLenum ty) {
    return ty == GL_BYTE || ty == GL_SHORT || ty == GL_INT || ty == GL_FLOAT || ty == GL_DOUBLE;
}

} // namespace

// The guest arena stays mapped for the lifetime of the context. Validate retained
// buffers over their full extent before libGL can keep a pointer into it.
uint8_t* Win::gl_span(uint32_t va, uint64_t bytes) {
    if (bytes <= UINT32_MAX)
        if (auto* p = gptr(va, static_cast<uint32_t>(bytes))) return p;
    _gl_bad_address = true;
    return nullptr;
}

namespace {

template<auto A, auto B>
constexpr bool same_call() {
    if constexpr (std::is_same_v<decltype(A), decltype(B)>) return A == B;
    else return false;
}

unsigned parameter_count(GLenum pname) {
    switch (pname) {
    case GL_AMBIENT: case GL_DIFFUSE: case GL_SPECULAR: case GL_POSITION:
    case GL_EMISSION: case GL_AMBIENT_AND_DIFFUSE: case GL_LIGHT_MODEL_AMBIENT:
    case GL_TEXTURE_ENV_COLOR: case GL_TEXTURE_BORDER_COLOR: case GL_TEXTURE_SWIZZLE_RGBA:
    case GL_OBJECT_PLANE: case GL_EYE_PLANE: return 4;
    case GL_SPOT_DIRECTION: case GL_COLOR_INDEXES: return 3;
    default: return 1;
    }
}

void* gl_buffer_offset(uint32_t va) {
    return reinterpret_cast<void*>(static_cast<uintptr_t>(va));
}

GLint gl_integer(GLenum pname) {
    GLint v = 0;
    glGetIntegerv(pname, &v);
    return v;
}

} // namespace

template<auto Fn>
uint32_t Win::gl_parameter(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    // The last argument is a vector. Copy via aligned storage, preserving the
    // original value when libGL rejects the query without writing a result.
    auto call = [&]<class T, class... Args>(T*, Args... args) {
        std::remove_const_t<T> data[4]{};
        constexpr unsigned slot = sizeof...(args);
        const unsigned n = same_call<Fn, glGetClipPlane>() ? 4 :
                           slot == 3 ? 1 : parameter_count(arg(regs, slot - 1));
        const unsigned bytes = n * sizeof(T);
        if (auto* p = gl_span(arg(regs, slot), bytes)) {
            memcpy(data, p, bytes);
            Fn(args..., data);
            if constexpr (!std::is_const<T>::value) memcpy(p, data, bytes);
        }
    };
    auto invoke = [&]<class... Args>(void (*)(Args...)) {
        // Infer the element type from the native declaration.
        typename std::tuple_element<sizeof...(Args) - 1, std::tuple<Args...>>::type ptr = nullptr;
        if constexpr (sizeof...(Args) == 2) call(ptr, arg(regs, 0));
        if constexpr (sizeof...(Args) == 3) call(ptr, arg(regs, 0), arg(regs, 1));
        if constexpr (sizeof...(Args) == 4) call(ptr, arg(regs, 0), static_cast<GLint>(arg(regs, 1)), arg(regs, 2));
    };
    invoke(Fn);
    return 0;
}

template<class T, bool Two>
uint32_t Win::gl_map_points(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    constexpr unsigned slots = sizeof(T) / 4;
    constexpr unsigned axis = 2 * slots + 2;
    const GLenum target = arg(regs, 0);
    const GLint us = arg(regs, axis - 1), uo = arg(regs, axis);
    const GLint vs = Two ? arg(regs, 2 * axis - 1) : 0, vo = Two ? arg(regs, 2 * axis) : 1;
    const int index = glint::map_index(target, Two);
    const int k = index < 0 ? 0 : glint::kMapSize[index];
    auto coord = [&](unsigned i) { return gl_scalar<T>(*this, regs, i); };
    auto submit = [&](const T* data, GLint u, GLint v) {
        if constexpr (Two) {
            auto fn = [] {
                if constexpr (sizeof(T) == 8) return glMap2d;
                else return glMap2f;
            }();
            fn(target, coord(1), coord(1 + slots), u, uo, coord(axis + 1), coord(axis + 1 + slots), v, vo, data);
        } else if constexpr (sizeof(T) == 8) glMap1d(target, coord(1), coord(3), u, uo, data);
        else glMap1f(target, coord(1), coord(2), u, uo, data);
    };
    if (!k || us < k || (Two && vs < k) || uo < 1 || vo < 1 ||
        uo > GLint(glint::kMaxEvalOrder) || vo > GLint(glint::kMaxEvalOrder)) {
        submit(nullptr, us, vs); // Let libGL report the enum or value error.
        return 0;
    }
    const uint64_t end = uint64_t(uo - 1) * us + uint64_t(vo - 1) * vs + k;
    const auto* src = gl_span(arg(regs, (Two ? 2 : 1) * axis + 1), end * sizeof(T));
    if (!src) return 0;
    // Pack only the control points, even when the guest strides are very large.
    std::vector<T> points(uo * vo * k);
    for (int i = 0; i < uo; ++i)
        for (int j = 0; j < vo; ++j)
            memcpy(points.data() + (i * vo + j) * k, src + (size_t(i) * us + size_t(j) * vs) * sizeof(T), k * sizeof(T));
    submit(points.data(), vo * k, k);
    return 0;
}

template<auto Fn>
uint32_t Win::gl_render_buffer(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    auto a = [&](unsigned i) { return arg(regs, i); };
    const GLsizei n = a(0);
    const uint32_t va = a(gl_slots(Fn) - 1);
    auto* p = va || n > 0 ? gl_span(va, n > 0 ? uint64_t(n) * 4 : 0) : nullptr;
    if (n > 0 && !p) return 0;
    if constexpr (same_call<Fn, glSelectBuffer>()) Fn(n, reinterpret_cast<GLuint*>(p));
    else Fn(n, a(1), reinterpret_cast<GLfloat*>(p));
    return 0;
}

template<auto Fn>
uint32_t Win::gl_texture_list(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    auto a = [&](unsigned i) { return arg(regs, i); };
    const GLsizei n = a(0);
    constexpr bool query = same_call<Fn, glAreTexturesResident>();
    const size_t count = n > 0 ? static_cast<size_t>(n) : 0;
    auto* src = count ? gl_span(a(1), count * sizeof(GLuint)) : nullptr;
    auto* other = count ? gl_span(a(2), count * (query ? 1 : sizeof(GLfloat))) : nullptr;
    if (count && (!src || !other)) return 0;
    std::vector<GLuint> ids(count);
    if (count) memcpy(ids.data(), src, count * sizeof(GLuint));
    if constexpr (query) return Fn(n, ids.data(), other);
    else {
        std::vector<GLfloat> values(count);
        if (count) memcpy(values.data(), other, count * sizeof(GLfloat));
        Fn(n, ids.data(), values.data());
    }
    return 0;
}

template<auto Fn>
uint32_t Win::gl_read_map(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    auto a = [&](unsigned i) { return arg(regs, i); };
    auto read = [&]<class T>(void (*get)(GLenum, GLenum, GLsizei, T*)) {
        const bool two = glint::map_index(a(0), true) >= 0;
        const int idx = glint::map_index(a(0), two);
        GLint order[2]{1, 1};
        if (idx >= 0 && a(1) == GL_COEFF) glGetMapiv(a(0), GL_ORDER, order);
        const size_t n = a(1) == GL_COEFF && idx >= 0 ? glint::kMapSize[idx] * order[0] * order[1] :
                         (two ? 2u : 1u) * (a(1) == GL_DOMAIN ? 2u : 1u);
        if (auto* p = gl_span(a(2), n * sizeof(T))) {
            std::vector<T> data(n);
            memcpy(data.data(), p, n * sizeof(T));
            get(a(0), a(1), n * sizeof(T), data.data());
            memcpy(p, data.data(), n * sizeof(T));
        }
    };
    if constexpr (same_call<Fn, glGetMapfv>()) read(glGetnMapfv);
    if constexpr (same_call<Fn, glGetMapiv>()) read(glGetnMapiv);
    if constexpr (same_call<Fn, glGetMapdv>()) read(glGetnMapdv);
    return 0;
}

template<auto Fn>
uint32_t Win::gl_read_pixel_map(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    auto a = [&](unsigned i) { return arg(regs, i); };
    auto read = [&]<class T>(void (*get)(GLenum, GLsizei, T*)) {
        if (gl_integer(GL_PIXEL_PACK_BUFFER_BINDING)) return get(a(0), 0, static_cast<T*>(gl_buffer_offset(a(1))));
        const unsigned n = a(0) >= GL_PIXEL_MAP_I_TO_I && a(0) <= GL_PIXEL_MAP_A_TO_A ?
            gl_integer(GL_PIXEL_MAP_I_TO_I_SIZE + (a(0) - GL_PIXEL_MAP_I_TO_I)) : 1;
        T data[glint::kMaxPixelMapTable]{};
        if (n > glint::kMaxPixelMapTable) return;
        if (auto* p = gl_span(a(1), n * sizeof(T))) {
            memcpy(data, p, n * sizeof(T));
            get(a(0), n * sizeof(T), data);
            memcpy(p, data, n * sizeof(T));
        }
    };
    if constexpr (same_call<Fn, glGetPixelMapfv>()) read(glGetnPixelMapfv);
    if constexpr (same_call<Fn, glGetPixelMapuiv>()) read(glGetnPixelMapuiv);
    if constexpr (same_call<Fn, glGetPixelMapusv>()) read(glGetnPixelMapusv);
    return 0;
}

template<auto Fn>
uint32_t Win::gl_write_pixel_map(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    auto a = [&](unsigned i) { return arg(regs, i); };
    auto upload = [&]<class T>(void (*fn)(GLenum, GLsizei, const T*)) {
        const GLsizei n = a(1);
        if (gl_integer(GL_PIXEL_UNPACK_BUFFER_BINDING)) return fn(a(0), n, static_cast<T*>(gl_buffer_offset(a(2))));
        if (n < 1 || n > GLsizei(glint::kMaxPixelMapTable)) return fn(a(0), n, nullptr);
        if (auto* p = gl_span(a(2), n * sizeof(T))) {
            T data[glint::kMaxPixelMapTable];
            memcpy(data, p, n * sizeof(T));
            fn(a(0), n, data);
        }
    };
    upload(Fn);
    return 0;
}

template<auto Fn>
uint32_t Win::gl_read_image(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    auto a = [&](unsigned i) { return arg(regs, i); };
    auto capacity = [&](uint32_t va) -> GLsizei {
        const uint64_t n = va < _arena_size ? _arena_size - va : 0;
        return n > 0x7fffffffu ? 0x7fffffff : n;
    };
    const uint32_t va = a(gl_slots(Fn) - 1);
    const bool pbo = gl_integer(GL_PIXEL_PACK_BUFFER_BINDING) != 0;
    auto* p = pbo ? static_cast<uint8_t*>(gl_buffer_offset(va)) : gl_span(va, 1);
    if (!pbo && !p) return 0;
    if constexpr (same_call<Fn, glGetTexImage>()) {
        if (pbo) glGetTexImage(a(0), a(1), a(2), a(3), p);
        else glGetnTexImage(a(0), a(1), a(2), a(3), capacity(va), p);
    } else {
        if (pbo) glGetPolygonStipple(p);
        else glGetnPolygonStipple(capacity(va), p);
    }
    return 0;
}

template<auto Fn>
uint32_t Win::gl_write_image(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    auto a = [&](unsigned i) { return arg(regs, i); };
    constexpr bool bitmap = same_call<Fn, glBitmap>(), stipple = same_call<Fn, glPolygonStipple>();
    constexpr bool image = same_call<Fn, glTexImage1D>();
    static_assert(bitmap || stipple || image || same_call<Fn, glTexSubImage1D>());
    const GLsizei w = bitmap ? a(0) : stipple ? 32 : a(3), h = bitmap ? a(1) : stipple ? 32 : 1;
    const GLenum fmt = bitmap || stipple ? GL_COLOR_INDEX : a(image ? 5 : 4);
    const GLenum type = bitmap || stipple ? GL_BITMAP : a(image ? 6 : 5);
    const uint32_t va = a(gl_slots(Fn) - 1);
    const bool pbo = gl_integer(GL_PIXEL_UNPACK_BUFFER_BINDING) != 0;
    const bool proxy = image && a(0) == GL_PROXY_TEXTURE_1D;
    // Keep the row-stride product representable before computing the span.
    if (!pbo && !proxy && (w > 16384 || h > 16384 || _gl_unpack_skip_rows > 65536 || _gl_unpack_row_len > 65536)) {
        _gl_bad_address = true;
        return 0;
    }
    const uint64_t bytes = pbo || proxy ? 0 : glint::image_bytes(false, w, h, 0, fmt, type);
    const uint8_t* p = nullptr;
    if (pbo) p = static_cast<uint8_t*>(gl_buffer_offset(va));
    else if (!proxy && bytes && (va || (!image && !bitmap))) {
        p = gl_span(va, bytes);
        if (!p) return 0;
    }
    if constexpr (bitmap) Fn(w, h, farg(*this, regs, 2), farg(*this, regs, 3), farg(*this, regs, 4), farg(*this, regs, 5), p);
    else if constexpr (stipple) Fn(p);
    else if constexpr (image) Fn(a(0), a(1), a(2), w, a(4), fmt, type, p);
    else Fn(a(0), a(1), a(2), w, fmt, type, p);
    return 0;
}

// glGetPointerv returns either an arena address or an offset into a bound VBO.
// Never return the address of host storage to the guest.
uint32_t Win::gl_guest_pointer(const void* ptr, bool vbo) const {
    const uintptr_t addr = reinterpret_cast<uintptr_t>(ptr);
    if (vbo) return addr <= UINT32_MAX ? static_cast<uint32_t>(addr) : 0u;
    if (!ptr) return 0u;
    const uintptr_t delta = addr - reinterpret_cast<uintptr_t>(_base);
    return delta < _arena_size ? static_cast<uint32_t>(delta) : 0u;
}

uint32_t Win::gl_get_pointer(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    if (auto* out = gl_span(arg(regs, 1), 4)) {
        const GLenum pname = arg(regs, 0);
        void* p = this;
        glGetPointerv(pname, &p);
        if (p != this) {
            GLenum binding = 0;
            switch (pname) {
            case GL_VERTEX_ARRAY_POINTER: binding = GL_VERTEX_ARRAY_BUFFER_BINDING; break;
            case GL_NORMAL_ARRAY_POINTER: binding = GL_NORMAL_ARRAY_BUFFER_BINDING; break;
            case GL_COLOR_ARRAY_POINTER: binding = GL_COLOR_ARRAY_BUFFER_BINDING; break;
            case GL_INDEX_ARRAY_POINTER: binding = GL_INDEX_ARRAY_BUFFER_BINDING; break;
            case GL_TEXTURE_COORD_ARRAY_POINTER: binding = GL_TEXTURE_COORD_ARRAY_BUFFER_BINDING; break;
            case GL_EDGE_FLAG_ARRAY_POINTER: binding = GL_EDGE_FLAG_ARRAY_BUFFER_BINDING; break;
            default: break;
            }
            const bool vbo = binding != 0 && gl_integer(binding) != 0;
            const uint32_t va = gl_guest_pointer(p, vbo);
            memcpy(out, &va, sizeof(va));
        }
    }
    return 0;
}

uint32_t Win::gl_index_pointer(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    const uint32_t type = arg(regs, 0), stride = arg(regs, 1), va = arg(regs, 2);
    const void* p = _gl_bound_vbo ? gl_buffer_offset(va) : va ? gl_span(va, 1) : nullptr;
    if (va && !p) return 0;
    glIndexPointer(type, stride, p);
    if (static_cast<GLint>(stride) >= 0 && (gl_valid_vtx_type(type) || type == GL_UNSIGNED_BYTE))
        _gl_arrays[3] = {va, 1, type, stride, _gl_bound_vbo != 0};
    return 0;
}

uint32_t Win::gl_edge_flag_pointer(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    const uint32_t stride = arg(regs, 0), va = arg(regs, 1);
    const void* p = _gl_bound_vbo ? gl_buffer_offset(va) : va ? gl_span(va, 1) : nullptr;
    if (va && !p) return 0;
    glEdgeFlagPointer(stride, p);
    if (static_cast<GLint>(stride) >= 0) _gl_arrays[4] = {va, 1, GL_UNSIGNED_BYTE, stride, _gl_bound_vbo != 0};
    return 0;
}

uint32_t Win::gl_interleaved_arrays(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    const uint32_t format = arg(regs, 0), stride = arg(regs, 1), va = arg(regs, 2);
    const void* p = _gl_bound_vbo ? gl_buffer_offset(va) : gl_span(va, 1);
    if (!_gl_bound_vbo && !p) return 0;
    glInterleavedArrays(format, stride, p);
    if (format < GL_V2F || format > GL_T4F_C4F_N3F_V4F || static_cast<int32_t>(stride) < 0) return 0;
    sync_gl_arrays(false);
    return 0;
}

// Keep draw-time range checks in step with the actual layouts chosen by libGL.
// Interleaving affects the current texture unit, a client stack pop can restore all.
void Win::sync_gl_arrays(bool all) {
    const unsigned active = gl_integer(GL_CLIENT_ACTIVE_TEXTURE) - GL_TEXTURE0;
    if (active >= 8) return;
    _gl_client_tex_unit = active;
    _gl_bound_vbo = gl_integer(GL_ARRAY_BUFFER_BINDING);
    _gl_bound_ibo = gl_integer(GL_ELEMENT_ARRAY_BUFFER_BINDING);
    auto read = [&](GlArrayState& arr, GLenum ptr, GLenum size, GLenum type, GLenum step, GLenum binding) {
        void* data = nullptr;
        glGetPointerv(ptr, &data);
        const bool vbo = gl_integer(binding) != 0;
        arr = {gl_guest_pointer(data, vbo), size <= 3 ? size : uint32_t(gl_integer(size)),
               type ? uint32_t(gl_integer(type)) : GL_UNSIGNED_BYTE, uint32_t(gl_integer(step)), vbo};
    };
    read(_gl_arrays[0], GL_VERTEX_ARRAY_POINTER, GL_VERTEX_ARRAY_SIZE, GL_VERTEX_ARRAY_TYPE, GL_VERTEX_ARRAY_STRIDE,
         GL_VERTEX_ARRAY_BUFFER_BINDING);
    read(_gl_arrays[1], GL_COLOR_ARRAY_POINTER, GL_COLOR_ARRAY_SIZE, GL_COLOR_ARRAY_TYPE, GL_COLOR_ARRAY_STRIDE,
         GL_COLOR_ARRAY_BUFFER_BINDING);
    read(_gl_arrays[2], GL_NORMAL_ARRAY_POINTER, 3, GL_NORMAL_ARRAY_TYPE, GL_NORMAL_ARRAY_STRIDE, GL_NORMAL_ARRAY_BUFFER_BINDING);
    read(_gl_arrays[3], GL_INDEX_ARRAY_POINTER, 1, GL_INDEX_ARRAY_TYPE, GL_INDEX_ARRAY_STRIDE, GL_INDEX_ARRAY_BUFFER_BINDING);
    read(_gl_arrays[4], GL_EDGE_FLAG_ARRAY_POINTER, 1, 0, GL_EDGE_FLAG_ARRAY_STRIDE, GL_EDGE_FLAG_ARRAY_BUFFER_BINDING);
    _gl_array_enabled = 0;
    for (GLenum cap : {GL_VERTEX_ARRAY, GL_COLOR_ARRAY, GL_NORMAL_ARRAY, GL_INDEX_ARRAY, GL_EDGE_FLAG_ARRAY}) {
        uint32_t slot;
        if (gl_array_slot(cap, slot) && glIsEnabled(cap)) _gl_array_enabled |= 1u << slot;
    }
    for (unsigned u = 0; u < 8; ++u) {
        if (!all && u != active) continue;
        if (all) glClientActiveTexture(GL_TEXTURE0 + u);
        read(_gl_tex_arrays[u], GL_TEXTURE_COORD_ARRAY_POINTER, GL_TEXTURE_COORD_ARRAY_SIZE, GL_TEXTURE_COORD_ARRAY_TYPE,
             GL_TEXTURE_COORD_ARRAY_STRIDE, GL_TEXTURE_COORD_ARRAY_BUFFER_BINDING);
        if (glIsEnabled(GL_TEXTURE_COORD_ARRAY)) _gl_tex_array_enabled |= 1u << u;
        else _gl_tex_array_enabled &= ~(1u << u);
    }
    if (all) glClientActiveTexture(GL_TEXTURE0 + active);
}

uint32_t Win::gl_pop_client_attrib(Machine&, abi::x86::VmRegs&) {
    if (!_gl_active) return 0;
    gl_ring_flush();
    const GLint depth = gl_integer(GL_CLIENT_ATTRIB_STACK_DEPTH);
    glPopClientAttrib();
    if (depth <= 0 || gl_integer(GL_CLIENT_ATTRIB_STACK_DEPTH) != depth - 1) return 0;
    sync_gl_arrays(true);
    _gl_pack_align = gl_integer(GL_PACK_ALIGNMENT);
    _gl_pack_row_len = gl_integer(GL_PACK_ROW_LENGTH);
    _gl_pack_skip_rows = gl_integer(GL_PACK_SKIP_ROWS);
    _gl_pack_skip_pixels = gl_integer(GL_PACK_SKIP_PIXELS);
    _gl_unpack_align = gl_integer(GL_UNPACK_ALIGNMENT);
    _gl_unpack_row_len = gl_integer(GL_UNPACK_ROW_LENGTH);
    _gl_unpack_skip_rows = gl_integer(GL_UNPACK_SKIP_ROWS);
    _gl_unpack_skip_pixels = gl_integer(GL_UNPACK_SKIP_PIXELS);
    return 0;
}

uint32_t Win::gl_enable_client_state(Machine&, abi::x86::VmRegs& regs) {
    const GLenum cap = arg(regs, 0);
    uint32_t slot = 0u;
    if (gl_array_slot(cap, slot)) _gl_array_enabled |= (1u << slot);
    else if (cap == GL_TEXTURE_COORD_ARRAY) _gl_tex_array_enabled |= (1u << _gl_client_tex_unit);
    if (_gl_active) { gl_ring_flush(); glEnableClientState(cap); }
    return 0u;
}
uint32_t Win::gl_disable_client_state(Machine&, abi::x86::VmRegs& regs) {
    const GLenum cap = arg(regs, 0);
    uint32_t slot = 0u;
    if (gl_array_slot(cap, slot)) _gl_array_enabled &= ~(1u << slot);
    else if (cap == GL_TEXTURE_COORD_ARRAY) _gl_tex_array_enabled &= ~(1u << _gl_client_tex_unit);
    if (_gl_active) { gl_ring_flush(); glDisableClientState(cap); }
    return 0u;
}
uint32_t Win::gl_vertex_pointer(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t sz = arg(regs, 0), ty = arg(regs, 1), st = arg(regs, 2), ptr_va = arg(regs, 3);
    if (sz < 2u || sz > 4u || !gl_valid_vtx_type(ty) || static_cast<int32_t>(st) < 0) return 0u;
    const void* ptr = _gl_bound_vbo ? reinterpret_cast<const void*>(static_cast<uintptr_t>(ptr_va)) : (ptr_va ? gptr(ptr_va, 1u) : nullptr);
    if (!_gl_bound_vbo && ptr_va && !ptr) return 0u;
    _gl_arrays[0] = {ptr_va, sz, ty, st, _gl_bound_vbo != 0};
    if (_gl_active) { gl_ring_flush(); glVertexPointer(static_cast<GLint>(sz), ty, static_cast<GLsizei>(st), ptr); }
    return 0u;
}
uint32_t Win::gl_color_pointer(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t sz = arg(regs, 0), ty = arg(regs, 1), st = arg(regs, 2), ptr_va = arg(regs, 3);
    if ((sz != 3u && sz != 4u) || !gl_type_bytes(ty) || static_cast<int32_t>(st) < 0) return 0u;
    const void* ptr = _gl_bound_vbo ? reinterpret_cast<const void*>(static_cast<uintptr_t>(ptr_va)) : (ptr_va ? gptr(ptr_va, 1u) : nullptr);
    if (!_gl_bound_vbo && ptr_va && !ptr) return 0u;
    _gl_arrays[1] = {ptr_va, sz, ty, st, _gl_bound_vbo != 0};
    if (_gl_active) { gl_ring_flush(); glColorPointer(static_cast<GLint>(sz), ty, static_cast<GLsizei>(st), ptr); }
    return 0u;
}
uint32_t Win::gl_normal_pointer(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t ty = arg(regs, 0), st = arg(regs, 1), ptr_va = arg(regs, 2);
    if (!gl_valid_nrm_type(ty) || static_cast<int32_t>(st) < 0) return 0u;
    const void* ptr = _gl_bound_vbo ? reinterpret_cast<const void*>(static_cast<uintptr_t>(ptr_va)) : (ptr_va ? gptr(ptr_va, 1u) : nullptr);
    if (!_gl_bound_vbo && ptr_va && !ptr) return 0u;
    _gl_arrays[2] = {ptr_va, 3u, ty, st, _gl_bound_vbo != 0};
    if (_gl_active) { gl_ring_flush(); glNormalPointer(ty, static_cast<GLsizei>(st), ptr); }
    return 0u;
}
uint32_t Win::gl_texcoord_pointer(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t sz = arg(regs, 0), ty = arg(regs, 1), st = arg(regs, 2), ptr_va = arg(regs, 3);
    if (sz < 1u || sz > 4u || !gl_valid_vtx_type(ty) || static_cast<int32_t>(st) < 0) return 0u;
    const void* ptr = _gl_bound_vbo ? reinterpret_cast<const void*>(static_cast<uintptr_t>(ptr_va)) : (ptr_va ? gptr(ptr_va, 1u) : nullptr);
    if (!_gl_bound_vbo && ptr_va && !ptr) return 0u;
    _gl_tex_arrays[_gl_client_tex_unit] = {ptr_va, sz, ty, st, _gl_bound_vbo != 0};
    if (_gl_active) { gl_ring_flush(); glTexCoordPointer(static_cast<GLint>(sz), ty, static_cast<GLsizei>(st), ptr); }
    return 0u;
}
void Win::gl_element(uint32_t at) const {
    auto fetch = [&](const GlArrayState& a, bool unit, GLfloat* v) {
        const uint32_t step = a.stride ? a.stride : a.size * gl_type_bytes(a.type);
        gl_fetch(_base + a.va + size_t{at} * step, a.type, a.size, unit, v);
    };
    for (uint32_t u = 0; u < 8u; ++u) {
        if (!(_gl_tex_array_enabled & (1u << u))) continue;
        GLfloat v[4]{0, 0, 0, 1};
        fetch(_gl_tex_arrays[u], false, v);
        glMultiTexCoord4f(GL_TEXTURE0 + u, v[0], v[1], v[2], v[3]);
    }
    if (_gl_array_enabled & 2u) {
        GLfloat v[4]{0, 0, 0, 1};
        fetch(_gl_arrays[1], true, v);
        glColor4f(v[0], v[1], v[2], v[3]);
    }
    if (_gl_array_enabled & 4u) {
        GLfloat v[3]{};
        fetch(_gl_arrays[2], true, v);
        glNormal3f(v[0], v[1], v[2]);
    }
    if (const GlArrayState& edge = _gl_arrays[4]; _gl_array_enabled & 16u) glEdgeFlag(_base[edge.va + size_t{at} * (edge.stride ? edge.stride : 1u)]);
    if (_gl_array_enabled & 1u) {
        GLfloat v[4]{0, 0, 0, 1};
        fetch(_gl_arrays[0], false, v);
        glVertex4f(v[0], v[1], v[2], v[3]);
    }
}
uint32_t Win::gl_draw_arrays(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0u;
    const GLint first = static_cast<GLint>(arg(regs, 1));
    const GLsizei count = static_cast<GLsizei>(arg(regs, 2));
    if (first < 0 || count <= 0) return 0u;
    const uint64_t end_v = static_cast<uint64_t>(first) + static_cast<uint64_t>(count);
    auto check_arr = [&](const GlArrayState& a) -> bool {
        if (a.vbo) return true;
        const uint32_t tb = gl_type_bytes(a.type);
        if (!tb || a.size == 0 || a.size > 4u || !a.va) return false;
        const uint64_t elem = static_cast<uint64_t>(a.size) * tb;
        const uint64_t step = a.stride ? a.stride : elem;
        const uint64_t need = (end_v - 1ull) * step + elem;
        return need <= _arena_size && gptr(a.va, static_cast<uint32_t>(need)) != nullptr;
    };
    for (uint32_t i = 0; i < sizeof(_gl_arrays) / sizeof(_gl_arrays[0]); ++i) {
        if ((_gl_array_enabled & (1u << i)) && !check_arr(_gl_arrays[i])) return 0u;
    }
    for (uint32_t u = 0; u < 8u; ++u) {
        if ((_gl_tex_array_enabled & (1u << u)) && !check_arr(_gl_tex_arrays[u])) return 0u;
    }
    gl_ring_flush();
    if (kGlSwap) {
        glBegin(arg(regs, 0));
        for (GLsizei i = 0; i < count; ++i) gl_element(static_cast<uint32_t>(first + i));
        glEnd();
    } else glDrawArrays(arg(regs, 0), first, count);
    return 0u;
}
uint32_t Win::gl_draw_elements(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0u;
    const GLenum mode = arg(regs, 0);
    const GLsizei count = static_cast<GLsizei>(arg(regs, 1));
    const GLenum type = arg(regs, 2);
    const uint32_t idx_va = arg(regs, 3);
    if (count <= 0) return 0u;
    const uint32_t itb = (type == GL_UNSIGNED_BYTE) ? 1u : (type == GL_UNSIGNED_SHORT) ? 2u : (type == GL_UNSIGNED_INT) ? 4u : 0u;
    if (!itb) return 0u;
    const uint8_t* idx = nullptr;
    auto index = [&](GLsizei i) -> uint32_t {
        return itb == 1u ? idx[i] : itb == 2u ? Vm::load<uint16_t>(idx + size_t(i) * 2u) : Vm::load<uint32_t>(idx + size_t(i) * 4u);
    };
    uint32_t max_idx = 0u;
    if (_gl_bound_ibo) {
        idx = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(idx_va));
    } else {
        const uint64_t ibytes = static_cast<uint64_t>(count) * itb;
        if (ibytes > _arena_size) return 0u;
        idx = gptr(idx_va, static_cast<uint32_t>(ibytes));
        if (!idx) return 0u;
        if (_gl_array_enabled || _gl_tex_array_enabled) {
            for (GLsizei i = 0; i < count; ++i) {
                if (const uint32_t v = index(i); v > max_idx) max_idx = v;
            }
        }
    }
    if (_gl_bound_ibo) {
        // Reject unvalidated client-side vertex arrays when indices live in a GPU IBO.
        for (uint32_t i = 0; i < sizeof(_gl_arrays) / sizeof(_gl_arrays[0]); ++i) {
            if ((_gl_array_enabled & (1u << i)) && !_gl_arrays[i].vbo) return 0u;
        }
        for (uint32_t u = 0; u < 8u; ++u) {
            if ((_gl_tex_array_enabled & (1u << u)) && !_gl_tex_arrays[u].vbo) return 0u;
        }
    } else {
        auto check_arr = [&](const GlArrayState& a) -> bool {
            if (a.vbo) return true;
            const uint32_t tb = gl_type_bytes(a.type);
            if (!tb || a.size == 0 || a.size > 4u || !a.va) return false;
            const uint64_t elem = static_cast<uint64_t>(a.size) * tb;
            const uint64_t step = a.stride ? a.stride : elem;
            const uint64_t need = static_cast<uint64_t>(max_idx) * step + elem;
            return need <= _arena_size && gptr(a.va, static_cast<uint32_t>(need)) != nullptr;
        };
        for (uint32_t i = 0; i < sizeof(_gl_arrays) / sizeof(_gl_arrays[0]); ++i) {
            if ((_gl_array_enabled & (1u << i)) && !check_arr(_gl_arrays[i])) return 0u;
        }
        for (uint32_t u = 0; u < 8u; ++u) {
            if ((_gl_tex_array_enabled & (1u << u)) && !check_arr(_gl_tex_arrays[u])) return 0u;
        }
    }
    gl_ring_flush();
    if (kGlSwap) {
        glBegin(mode);
        for (GLsizei i = 0; i < count; ++i) gl_element(index(i));
        glEnd();
    } else glDrawElements(mode, count, type, idx);
    return 0u;
}
uint32_t Win::gl_array_element(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0u;
    const GLint idx = static_cast<GLint>(arg(regs, 0));
    if (idx < 0) return 0u;
    auto check_arr = [&](const GlArrayState& a) -> bool {
        if (a.vbo) return true;
        const uint32_t tb = gl_type_bytes(a.type);
        if (!tb || a.size == 0 || a.size > 4u || !a.va) return false;
        const uint64_t elem = static_cast<uint64_t>(a.size) * tb;
        const uint64_t step = a.stride ? a.stride : elem;
        const uint64_t need = static_cast<uint64_t>(idx) * step + elem;
        return need <= _arena_size && gptr(a.va, static_cast<uint32_t>(need)) != nullptr;
    };
    for (uint32_t i = 0; i < sizeof(_gl_arrays) / sizeof(_gl_arrays[0]); ++i) {
        if ((_gl_array_enabled & (1u << i)) && !check_arr(_gl_arrays[i])) return 0u;
    }
    for (uint32_t u = 0; u < 8u; ++u) {
        if ((_gl_tex_array_enabled & (1u << u)) && !check_arr(_gl_tex_arrays[u])) return 0u;
    }
    gl_ring_flush();
    if (kGlSwap) gl_element(static_cast<uint32_t>(idx));
    else glArrayElement(idx);
    return 0u;
}
uint32_t Win::gl_lock_arrays_ext(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glLockArraysEXT(static_cast<GLint>(arg(regs, 0)), static_cast<GLsizei>(arg(regs, 1))); }
    return 0u;
}
uint32_t Win::gl_unlock_arrays_ext(Machine&, abi::x86::VmRegs&) { if (_gl_active) { gl_ring_flush(); glUnlockArraysEXT(); } return 0u; }

uint32_t Win::gl_gen_buffers(Machine&, abi::x86::VmRegs& regs) {
    const GLsizei n = static_cast<GLsizei>(arg(regs, 0));
    const uint32_t dst = arg(regs, 1);
    if (_gl_active && n > 0 && n <= 4096 && dst && gptr(dst, static_cast<uint32_t>(n) * 4u)) {
        gl_ring_flush();
        std::vector<GLuint> ids(static_cast<size_t>(n));
        glGenBuffers(n, ids.data());
        Vm::store(gptr(dst, static_cast<uint32_t>(n) * 4u), ids.data(), ids.size());
    }
    return 0u;
}
uint32_t Win::gl_delete_buffers(Machine&, abi::x86::VmRegs& regs) {
    const GLsizei n = static_cast<GLsizei>(arg(regs, 0));
    const uint32_t src = arg(regs, 1);
    if (_gl_active && n > 0 && n <= 4096 && src && gptr(src, static_cast<uint32_t>(n) * 4u)) {
        gl_ring_flush();
        std::vector<GLuint> ids(static_cast<size_t>(n));
        Vm::load(ids.data(), gptr(src, static_cast<uint32_t>(n) * 4u), ids.size());
        glDeleteBuffers(n, ids.data());
    }
    return 0u;
}
uint32_t Win::gl_bind_buffer(Machine&, abi::x86::VmRegs& regs) {
    const GLenum target = arg(regs, 0);
    const GLuint id = arg(regs, 1);
    if (target == GL_ARRAY_BUFFER) _gl_bound_vbo = id;
    else if (target == GL_ELEMENT_ARRAY_BUFFER) _gl_bound_ibo = id;
    if (_gl_active) { gl_ring_flush(); glBindBuffer(target, id); }
    return 0u;
}
uint32_t Win::gl_buffer_data(Machine&, abi::x86::VmRegs& regs) {
    const int32_t sz32 = static_cast<int32_t>(arg(regs, 1));
    if (sz32 < 0 || static_cast<uint32_t>(sz32) > _arena_size) return 0u;
    const GLsizeiptr sz = static_cast<GLsizeiptr>(sz32);
    const uint32_t data_va = arg(regs, 2);
    const void* p = nullptr;
    if (data_va && sz > 0) {
        p = gptr(data_va, static_cast<uint32_t>(sz));
        if (!p) return 0u;
    }
    if (_gl_active) { gl_ring_flush(); glBufferData(arg(regs, 0), sz, p, arg(regs, 3)); }
    return 0u;
}
uint32_t Win::gl_buffer_sub_data(Machine&, abi::x86::VmRegs& regs) {
    const int32_t off32 = static_cast<int32_t>(arg(regs, 1));
    const int32_t sz32 = static_cast<int32_t>(arg(regs, 2));
    if (off32 < 0 || sz32 <= 0 || static_cast<uint32_t>(sz32) > _arena_size) return 0u;
    const uint32_t data_va = arg(regs, 3);
    const void* p = data_va ? gptr(data_va, static_cast<uint32_t>(sz32)) : nullptr;
    if (_gl_active && p) { gl_ring_flush(); glBufferSubData(arg(regs, 0), static_cast<GLintptr>(off32), static_cast<GLsizeiptr>(sz32), p); }
    return 0u;
}

uint32_t Win::gl_lightf(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glLightf(arg(regs, 0), arg(regs, 1), farg(*this, regs, 2)); } return 0u; }
uint32_t Win::gl_lighti(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glLightf(arg(regs, 0), arg(regs, 1), static_cast<GLfloat>(static_cast<int32_t>(arg(regs, 2)))); } return 0u; }
uint32_t Win::gl_lightfv(Machine&, abi::x86::VmRegs& regs) {
    const GLenum p = arg(regs, 1);
    const uint32_t n = (p == GL_SPOT_DIRECTION) ? 3u : ((p == GL_AMBIENT || p == GL_DIFFUSE || p == GL_SPECULAR || p == GL_POSITION) ? 4u : 1u);
    if (_gl_active) if (const uint8_t* ptr = gptr(arg(regs, 2), n * 4u)) { gl_ring_flush(); GLfloat v[4]{}; Vm::load(v, ptr, n); glLightfv(arg(regs, 0), p, v); }
    return 0u;
}
uint32_t Win::gl_light_modelf(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glLightModelf(arg(regs, 0), farg(*this, regs, 1)); } return 0u; }
uint32_t Win::gl_light_modeli(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glLightModeli(arg(regs, 0), static_cast<GLint>(arg(regs, 1))); } return 0u; }
uint32_t Win::gl_light_modelfv(Machine&, abi::x86::VmRegs& regs) {
    const GLenum p = arg(regs, 0);
    const uint32_t n = (p == GL_LIGHT_MODEL_AMBIENT) ? 4u : 1u;
    if (_gl_active) if (const uint8_t* ptr = gptr(arg(regs, 1), n * 4u)) { gl_ring_flush(); GLfloat v[4]{}; Vm::load(v, ptr, n); glLightModelfv(p, v); }
    return 0u;
}
uint32_t Win::gl_materialf(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glMaterialf(arg(regs, 0), arg(regs, 1), farg(*this, regs, 2)); } return 0u; }
uint32_t Win::gl_materiali(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glMateriali(arg(regs, 0), arg(regs, 1), static_cast<GLint>(arg(regs, 2))); } return 0u; }
uint32_t Win::gl_materialfv(Machine&, abi::x86::VmRegs& regs) {
    const GLenum p = arg(regs, 1);
    const uint32_t n = (p == GL_SHININESS) ? 1u : 4u;
    if (_gl_active) if (const uint8_t* ptr = gptr(arg(regs, 2), n * 4u)) { gl_ring_flush(); GLfloat v[4]{}; Vm::load(v, ptr, n); glMaterialfv(arg(regs, 0), p, v); }
    return 0u;
}
uint32_t Win::gl_color_material(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glColorMaterial(arg(regs, 0), arg(regs, 1)); } return 0u; }

uint32_t Win::gl_gen_textures(Machine&, abi::x86::VmRegs& regs) {
    const GLsizei n = static_cast<GLsizei>(arg(regs, 0));
    const uint32_t dst = arg(regs, 1);
    if (_gl_active && n > 0 && n <= 8192 && dst && gptr(dst, static_cast<uint32_t>(n) * 4u)) {
        gl_ring_flush();
        std::vector<GLuint> ids(static_cast<size_t>(n));
        glGenTextures(n, ids.data());
        Vm::store(gptr(dst, static_cast<uint32_t>(n) * 4u), ids.data(), ids.size());
    }
    return 0u;
}
uint32_t Win::gl_delete_textures(Machine&, abi::x86::VmRegs& regs) {
    const GLsizei n = static_cast<GLsizei>(arg(regs, 0));
    const uint32_t src = arg(regs, 1);
    if (_gl_active && n > 0 && n <= 8192 && src && gptr(src, static_cast<uint32_t>(n) * 4u)) {
        gl_ring_flush();
        std::vector<GLuint> ids(static_cast<size_t>(n));
        Vm::load(ids.data(), gptr(src, static_cast<uint32_t>(n) * 4u), ids.size());
        glDeleteTextures(n, ids.data());
    }
    return 0u;
}
uint32_t Win::gl_bind_texture(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glBindTexture(arg(regs, 0), arg(regs, 1)); } return 0u; }
uint32_t Win::gl_is_texture(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0u;
    gl_ring_flush();
    return glIsTexture(arg(regs, 0));
}
uint32_t Win::gl_tex_image_2d(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0u;
    const GLsizei w = static_cast<GLsizei>(arg(regs, 3));
    const GLsizei h = static_cast<GLsizei>(arg(regs, 4));
    const GLint border = static_cast<GLint>(arg(regs, 5));
    const GLenum fmt = arg(regs, 6), type = arg(regs, 7);
    const uint32_t pva = arg(regs, 8);
    const void* p = nullptr;
    if (pva) {
        if (border < 0 || border > 1) return 0u;
        const uint64_t bytes = gl_image_bytes(w + border * 2, h + border * 2, fmt, type,
                                              _gl_unpack_align, _gl_unpack_row_len, _gl_unpack_skip_rows, _gl_unpack_skip_pixels);
        if (!bytes || bytes > _arena_size) return 0u;
        p = gptr(pva, static_cast<uint32_t>(bytes));
        if (!p) return 0u;
    }
    gl_ring_flush();
    glTexImage2D(arg(regs, 0), static_cast<GLint>(arg(regs, 1)), static_cast<GLint>(arg(regs, 2)),
                 w, h, border, fmt, type, p);
    return 0u;
}
uint32_t Win::gl_tex_sub_image_2d(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0u;
    const GLsizei w = static_cast<GLsizei>(arg(regs, 4));
    const GLsizei h = static_cast<GLsizei>(arg(regs, 5));
    const GLenum fmt = arg(regs, 6), type = arg(regs, 7);
    const uint32_t pva = arg(regs, 8);
    if (!pva) return 0u;
    const uint64_t bytes = gl_image_bytes(w, h, fmt, type, _gl_unpack_align, _gl_unpack_row_len, _gl_unpack_skip_rows, _gl_unpack_skip_pixels);
    if (!bytes || bytes > _arena_size) return 0u;
    const void* p = gptr(pva, static_cast<uint32_t>(bytes));
    if (!p) return 0u;
    gl_ring_flush();
    glTexSubImage2D(arg(regs, 0), static_cast<GLint>(arg(regs, 1)), static_cast<GLint>(arg(regs, 2)),
                    static_cast<GLint>(arg(regs, 3)), w, h, fmt, type, p);
    return 0u;
}
uint32_t Win::gl_copy_tex_image_2d(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) {
        gl_ring_flush();
        glCopyTexImage2D(arg(regs, 0), static_cast<GLint>(arg(regs, 1)), arg(regs, 2),
                         static_cast<GLint>(arg(regs, 3)), static_cast<GLint>(arg(regs, 4)),
                         static_cast<GLsizei>(arg(regs, 5)), static_cast<GLsizei>(arg(regs, 6)),
                         static_cast<GLint>(arg(regs, 7)));
    }
    return 0u;
}
uint32_t Win::gl_copy_tex_sub_image_2d(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) {
        gl_ring_flush();
        glCopyTexSubImage2D(arg(regs, 0), static_cast<GLint>(arg(regs, 1)), static_cast<GLint>(arg(regs, 2)),
                            static_cast<GLint>(arg(regs, 3)), static_cast<GLint>(arg(regs, 4)),
                            static_cast<GLint>(arg(regs, 5)), static_cast<GLsizei>(arg(regs, 6)),
                            static_cast<GLsizei>(arg(regs, 7)));
    }
    return 0u;
}
uint32_t Win::gl_tex_parameteri(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glTexParameteri(arg(regs, 0), arg(regs, 1), static_cast<GLint>(arg(regs, 2))); }
    return 0u;
}
uint32_t Win::gl_tex_parameterf(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glTexParameterf(arg(regs, 0), arg(regs, 1), farg(*this, regs, 2)); }
    return 0u;
}
uint32_t Win::gl_tex_parameterfv(Machine&, abi::x86::VmRegs& regs) {
    const GLenum p = arg(regs, 1);
    const uint32_t n = (p == GL_TEXTURE_BORDER_COLOR) ? 4u : 1u;
    if (_gl_active) if (const uint8_t* ptr = gptr(arg(regs, 2), n * 4u)) { gl_ring_flush(); GLfloat v[4]{}; Vm::load(v, ptr, n); glTexParameterfv(arg(regs, 0), p, v); }
    return 0u;
}
uint32_t Win::gl_tex_envi(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glTexEnvi(arg(regs, 0), arg(regs, 1), static_cast<GLint>(arg(regs, 2))); }
    return 0u;
}
uint32_t Win::gl_tex_envf(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glTexEnvf(arg(regs, 0), arg(regs, 1), farg(*this, regs, 2)); }
    return 0u;
}
uint32_t Win::gl_tex_envfv(Machine&, abi::x86::VmRegs& regs) {
    const GLenum p = arg(regs, 1);
    const uint32_t n = (p == GL_TEXTURE_ENV_COLOR) ? 4u : 1u;
    if (_gl_active) if (const uint8_t* ptr = gptr(arg(regs, 2), n * 4u)) { gl_ring_flush(); GLfloat v[4]{}; Vm::load(v, ptr, n); glTexEnvfv(arg(regs, 0), p, v); }
    return 0u;
}
uint32_t Win::gl_pixel_storef(Machine&, abi::x86::VmRegs& regs) {
    const float v = farg(*this, regs, 1);
    if (!(v >= -2147483648.0f && v < 2147483648.0f)) return 0;
    return gl_pixel_store(arg(regs, 0), static_cast<GLint>(v < 0.0f ? v - 0.5f : v + 0.5f));
}

uint32_t Win::gl_pixel_storei(Machine&, abi::x86::VmRegs& regs) {
    return gl_pixel_store(arg(regs, 0), static_cast<GLint>(arg(regs, 1)));
}

// Keep both entry points in sync with the bounds checks on guest image transfers.
uint32_t Win::gl_pixel_store(uint32_t pname, int32_t param) {
    if (pname == GL_UNPACK_SWAP_BYTES || pname == GL_PACK_SWAP_BYTES) param = (param != 0) != kGlSwap;
    if (pname == 0x806Bu /* GL_PACK_SKIP_IMAGES */ || pname == 0x806Cu /* GL_PACK_IMAGE_HEIGHT */ ||
        pname == 0x806Du /* GL_UNPACK_SKIP_IMAGES */ || pname == 0x806Eu /* GL_UNPACK_IMAGE_HEIGHT */) {
        return 0u;
    }
    if (pname == GL_PACK_ALIGNMENT) {
        if (param != 1 && param != 2 && param != 4 && param != 8) return 0u;
        _gl_pack_align = static_cast<uint32_t>(param);
    } else if (pname == GL_UNPACK_ALIGNMENT) {
        if (param != 1 && param != 2 && param != 4 && param != 8) return 0u;
        _gl_unpack_align = static_cast<uint32_t>(param);
    } else if (pname == 0x0D02 /* GL_PACK_ROW_LENGTH */) {
        if (param < 0) return 0u;
        _gl_pack_row_len = static_cast<uint32_t>(param);
    } else if (pname == 0x0CF2 /* GL_UNPACK_ROW_LENGTH */) {
        if (param < 0) return 0u;
        _gl_unpack_row_len = static_cast<uint32_t>(param);
    } else if (pname == 0x0D03 /* GL_PACK_SKIP_ROWS */) {
        if (param < 0) return 0u;
        _gl_pack_skip_rows = static_cast<uint32_t>(param);
    } else if (pname == 0x0D04 /* GL_PACK_SKIP_PIXELS */) {
        if (param < 0) return 0u;
        _gl_pack_skip_pixels = static_cast<uint32_t>(param);
    } else if (pname == 0x0CF3 /* GL_UNPACK_SKIP_ROWS */) {
        if (param < 0) return 0u;
        _gl_unpack_skip_rows = static_cast<uint32_t>(param);
    } else if (pname == 0x0CF4 /* GL_UNPACK_SKIP_PIXELS */) {
        if (param < 0) return 0u;
        _gl_unpack_skip_pixels = static_cast<uint32_t>(param);
    }
    if (_gl_active) { gl_ring_flush(); glPixelStorei(pname, param); }
    return 0u;
}
uint32_t Win::gl_active_texture(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glActiveTexture(arg(regs, 0)); } return 0u; }
uint32_t Win::gl_client_active_texture(Machine&, abi::x86::VmRegs& regs) {
    const GLenum tex = arg(regs, 0);
    if (tex < GL_TEXTURE0 || tex >= GL_TEXTURE0 + 8u) return 0u;
    _gl_client_tex_unit = tex - GL_TEXTURE0;
    if (_gl_active) { gl_ring_flush(); glClientActiveTexture(tex); }
    return 0u;
}
uint32_t Win::gl_read_pixels(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0u;
    const GLsizei w = static_cast<GLsizei>(arg(regs, 2)), h = static_cast<GLsizei>(arg(regs, 3));
    const GLenum fmt = arg(regs, 4), type = arg(regs, 5);
    const uint32_t dst = arg(regs, 6);
    if (!dst) return 0u;
    const uint64_t bytes = gl_image_bytes(w, h, fmt, type, _gl_pack_align, _gl_pack_row_len, _gl_pack_skip_rows, _gl_pack_skip_pixels);
    if (!bytes || bytes > _arena_size) return 0u;
    if (uint8_t* p = gptr(dst, static_cast<uint32_t>(bytes))) {
        gl_ring_flush();
        glReadPixels(static_cast<GLint>(arg(regs, 0)), static_cast<GLint>(arg(regs, 1)), w, h, fmt, type, p);
    }
    return 0u;
}
uint32_t Win::gl_draw_pixels(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0u;
    const GLsizei w = static_cast<GLsizei>(arg(regs, 0)), h = static_cast<GLsizei>(arg(regs, 1));
    const GLenum fmt = arg(regs, 2), type = arg(regs, 3);
    const uint32_t src = arg(regs, 4);
    if (!src) return 0u;
    const uint64_t bytes = gl_image_bytes(w, h, fmt, type, _gl_unpack_align, _gl_unpack_row_len, _gl_unpack_skip_rows, _gl_unpack_skip_pixels);
    if (!bytes || bytes > _arena_size) return 0u;
    if (const uint8_t* p = gptr(src, static_cast<uint32_t>(bytes))) {
        gl_ring_flush();
        glDrawPixels(w, h, fmt, type, p);
    }
    return 0u;
}
uint32_t Win::gl_raster_pos2i(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glRasterPos2i(static_cast<GLint>(arg(regs, 0)), static_cast<GLint>(arg(regs, 1))); }
    return 0u;
}
uint32_t Win::gl_raster_pos2f(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glRasterPos2f(farg(*this, regs, 0), farg(*this, regs, 1)); }
    return 0u;
}

uint32_t Win::gl_gen_lists(Machine&, abi::x86::VmRegs& regs) { if (!_gl_active) return 0u; gl_ring_flush(); return glGenLists(static_cast<GLsizei>(arg(regs, 0))); }
uint32_t Win::gl_delete_lists(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glDeleteLists(arg(regs, 0), static_cast<GLsizei>(arg(regs, 1))); } return 0u; }
uint32_t Win::gl_new_list(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glNewList(arg(regs, 0), arg(regs, 1)); } return 0u; }
uint32_t Win::gl_end_list(Machine&, abi::x86::VmRegs&) { if (_gl_active) { gl_ring_flush(); glEndList(); } return 0u; }
uint32_t Win::gl_call_list(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glCallList(arg(regs, 0)); } return 0u; }
uint32_t Win::gl_call_lists(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0u;
    const GLsizei n = static_cast<GLsizei>(arg(regs, 0));
    const GLenum type = arg(regs, 1);
    const uint32_t pva = arg(regs, 2);
    if (n <= 0 || !pva) return 0u;
    const uint32_t tb = gl_type_bytes(type);
    const uint64_t bytes = static_cast<uint64_t>(n) * tb;
    if (!tb || bytes > _arena_size) return 0u;
    if (const uint8_t* p = gptr(pva, static_cast<uint32_t>(bytes))) { gl_ring_flush(); glCallLists(n, type, p); }
    return 0u;
}
uint32_t Win::gl_list_base(Machine&, abi::x86::VmRegs& regs) { if (_gl_active) { gl_ring_flush(); glListBase(arg(regs, 0)); } return 0u; }

// ============================================================================
// GLU32 helpers (gluPerspective, gluLookAt, gluOrtho2D, gluBuild2DMipmaps)
// ============================================================================

uint32_t Win::glu_perspective(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0u;
    gl_ring_flush();
    const double fovy = darg(*this, regs, 0);
    const double aspect = darg(*this, regs, 2);
    const double znear = darg(*this, regs, 4);
    const double zfar = darg(*this, regs, 6);
    if (znear <= 0.0 || zfar <= znear || aspect <= 0.0) return 0u;
    const float rad = static_cast<float>(fovy * 0.5 * (3.14159265358979323846 / 180.0));
    const float s = usr::sinf(rad), c = usr::cosf(rad);
    if (c == 0.0f) return 0u;
    const double top = znear * static_cast<double>(s / c);
    const double right = top * aspect;
    glFrustum(-right, right, -top, top, znear, zfar);
    return 0u;
}

uint32_t Win::glu_look_at(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0u;
    gl_ring_flush();
    const float ex = static_cast<float>(darg(*this, regs, 0));
    const float ey = static_cast<float>(darg(*this, regs, 2));
    const float ez = static_cast<float>(darg(*this, regs, 4));
    const float cx = static_cast<float>(darg(*this, regs, 6));
    const float cy = static_cast<float>(darg(*this, regs, 8));
    const float cz = static_cast<float>(darg(*this, regs, 10));
    const float ux = static_cast<float>(darg(*this, regs, 12));
    const float uy = static_cast<float>(darg(*this, regs, 14));
    const float uz = static_cast<float>(darg(*this, regs, 16));
    float fx = cx - ex, fy = cy - ey, fz = cz - ez;
    const float fl = usr::sqrtf(fx * fx + fy * fy + fz * fz);
    if (fl > 0.0f) { fx /= fl; fy /= fl; fz /= fl; }
    float sx = fy * uz - fz * uy, sy = fz * ux - fx * uz, sz = fx * uy - fy * ux;
    const float sl = usr::sqrtf(sx * sx + sy * sy + sz * sz);
    if (sl > 0.0f) { sx /= sl; sy /= sl; sz /= sl; }
    const float vx = sy * fz - sz * fy, vy = sz * fx - sx * fz, vz = sx * fy - sy * fx;
    const GLfloat m[16] = {
        sx, vx, -fx, 0.0f,
        sy, vy, -fy, 0.0f,
        sz, vz, -fz, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f,
    };
    glMultMatrixf(m);
    glTranslatef(-ex, -ey, -ez);
    return 0u;
}

uint32_t Win::glu_ortho2d(Machine&, abi::x86::VmRegs& regs) {
    if (_gl_active) { gl_ring_flush(); glOrtho(darg(*this, regs, 0), darg(*this, regs, 2), darg(*this, regs, 4), darg(*this, regs, 6), -1.0, 1.0); }
    return 0u;
}

uint32_t Win::glu_build_2d_mipmaps(Machine&, abi::x86::VmRegs& regs) {
    if (!_gl_active) return 0u;
    const GLsizei w = static_cast<GLsizei>(arg(regs, 2)), h = static_cast<GLsizei>(arg(regs, 3));
    const GLenum fmt = arg(regs, 4), type = arg(regs, 5);
    const uint32_t pva = arg(regs, 6);
    if (!pva) return 0u;
    const uint64_t bytes = gl_image_bytes(w, h, fmt, type, _gl_unpack_align, _gl_unpack_row_len, _gl_unpack_skip_rows, _gl_unpack_skip_pixels);
    if (!bytes || bytes > _arena_size) return 0u;
    if (const void* p = gptr(pva, static_cast<uint32_t>(bytes))) {
        gl_ring_flush();
        glTexImage2D(arg(regs, 0), 0, static_cast<GLint>(arg(regs, 1)), w, h, 0, fmt, type, p);
    }
    return 0u;
}

uint32_t Win::glu_error_string(Machine&, abi::x86::VmRegs&) {
    constexpr uint32_t kKey = 0xFFFF0001u;
    const auto it = _gl_string_cache.find(kKey);
    if (it != _gl_string_cache.end()) return it->second;
    const uint32_t va = heap_alloc(16u, true);
    if (va) {
        write_cstr(va, 16u, "no error");
        _gl_string_cache[kKey] = va;
    }
    return va;
}

} // namespace vrtl
