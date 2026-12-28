// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

// Exercise the recorder and matrix replay on the host, without a DRM device.
#include "gl/gl_int.h"
#include "gl/gl_glsl_int.h"
#include <assert.h>
#include <stdlib.h>

// Host heap with a byte budget, so exhaustion is reproducible.
static size_t g_budget = static_cast<size_t>(-1);

void* usr::malloc(size_t size) {
    if (size > g_budget) return nullptr;
    auto* p = static_cast<size_t*>(::malloc(size + 16));
    if (!p) return nullptr;
    g_budget -= size;
    *p = size;
    return reinterpret_cast<char*>(p) + 16;
}

void usr::free(void* ptr) {
    if (!ptr) return;
    auto* p = reinterpret_cast<size_t*>(static_cast<char*>(ptr) - 16);
    g_budget += *p;
    ::free(p);
}

void usr::init_heap(abi::IoRing*) {}

static void record_steps(GLuint list, unsigned steps, GLenum mode = GL_COMPILE) {
    glNewList(list, mode);
    for (unsigned i = 0; i < steps; ++i) glTranslatef(1, 0, 0);
    glEndList();
}

static float translation() {
    GLfloat matrix[16]{};
    glGetFloatv(GL_MODELVIEW_MATRIX, matrix);
    assert(matrix[15] == 1.0f); // the query must have written the matrix
    return matrix[12];
}

// The host fixture has no GPU. Check the immutable payload before upload,
// including a run spanning blocks and inheriting its first normal.
static void test_mesh() {
    using namespace glint;
    DlBlock a{}, b{};
    a.next = &b;
    a.ops[a.count++] = {DlOpKind::kBegin, GL_QUADS, {}};
    for (unsigned i = 0; i < 4; ++i)
        a.ops[a.count++] = {DlOpKind::kVertex4f, 0, {float(i), 0, 0, 2}};
    a.ops[a.count++] = {DlOpKind::kEnd, 0, {}};
    a.ops[a.count++] = {DlOpKind::kNormal3f, 0, {0, 0, -1}};
    b.ops[b.count++] = {DlOpKind::kBegin, GL_QUAD_STRIP, {}};
    for (unsigned i = 0; i < 4; ++i)
        b.ops[b.count++] = {DlOpKind::kVertex4f, 0, {0, float(i), 0, 1}};
    b.ops[b.count++] = {DlOpKind::kEnd, 0, {}};
    b.ops[b.count++] = {DlOpKind::kNormal3f, 0, {0, 1, 0}};
    glNormal3f(0, 0, 1);
    DlMesh m{};
    gpu::Vec<uint32_t> vertices;
    gpu::Vec<uint16_t> indices;
    assert(dl_mesh(&a, 0, m, vertices, indices));
    assert(m.inherited && m.initial[2] == 1 && m.normal[2] == -1 && m.end == &b && m.last == 5);
    assert(m.vertices == 8 && vertices.size() == 56 && m.indices == 12 && indices.size() == 12);
    auto value = [&](unsigned j) { return __builtin_bit_cast(float, abi::le32_to_cpu(vertices[j])); };
    assert(value(3) == 2 && value(6) == 1 && value(4 * 7 + 6) == -1);
    const unsigned expected[] = {0, 1, 3, 1, 2, 3, 4, 5, 7, 6, 4, 7};
    for (unsigned i = 0; i < 12; ++i) assert(abi::le16_to_cpu(indices[i]) == expected[i]);
    auto run = [&](DlBlock* first) {
        m = {};
        vertices.clear(), indices.clear();
        return dl_mesh(first, 0, m, vertices, indices);
    };
    b.ops[3].kind = DlOpKind::kColor4f;
    assert(!run(&b)); // per-vertex color changes require ordinary replay
    assert(run(&a) && m.end == &a && m.last == 5 && !m.normal); // keep the first quad
    assert(m.vertices == 4 && vertices.size() == 16 && m.indices == 6 && indices.size() == 6);
    b.ops[3].kind = DlOpKind::kVertex4f;
    b.ops[0].e0 = GL_TRIANGLE_STRIP;
    assert(run(&b) && vertices.size() == 16 && indices.empty() && !m.normal && value(9) == 2);
    b.count = 5;
    assert(!run(&b)); // no matching End
}

int main() {
    test_mesh();
    // This host fixture has no DRM device. Enable queries on the zero-initialized
    // compatibility context before setting up the modelview stack.
    glint::ctx().ready = true;
    {
        // Shader support alone does not determine the window depth format.
        auto& g = glint::ctx();
        static glint::GlslState shaders{};
        g.glsl = &shaders;
        GLint bits = 0;
        g.z_is_24s8 = false;
        glGetIntegerv(GL_DEPTH_BITS, &bits);
        assert(bits == 16);
        g.z_is_24s8 = true;
        glGetIntegerv(GL_DEPTH_BITS, &bits);
        assert(bits == 24);
        g.z_is_24s8 = false;
        g.glsl = nullptr;
        const uint32_t pixel = 0xabcdffffu;
        const auto z16 = glint::ds_load(abi::PipeFmt::kZ16Unorm, &pixel);
        assert(z16.z == 1.0 && z16.s == 0);
        const auto z24 = glint::ds_load(abi::PipeFmt::kZ24UnormS8Uint, &pixel);
        assert(z24.z == 0xcdffffu / 16777215.0 && z24.s == 0xab);
    }
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    // The name table grows on demand: well past the old fixed limit of 64.
    const GLuint first = glGenLists(200);
    assert(first == 1);
    assert(glGenLists(1) == 201);
    glDeleteLists(201, 1);
    for (unsigned i = 0; i < 200; ++i) record_steps(first + i, i + 1);
    glCallList(first);
    glCallList(first + 199);
    assert(translation() == 201);
    glDeleteLists(first, 200);
    glLoadIdentity();

    const GLuint list = glGenLists(3);
    assert(list != 0);
    record_steps(list, 1025);
    assert(translation() == 0);
    glCallList(list);
    assert(translation() == 1025);

    // A failed replacement must neither publish a prefix nor lose the old recording.
    g_budget = 64 * 1024;
    record_steps(list, 100000);
    assert(glGetError() == GL_OUT_OF_MEMORY);
    g_budget = static_cast<size_t>(-1) / 2;
    glLoadIdentity();
    glCallList(list);
    assert(translation() == 1025);

    // Reuse blocks after failed and successful recompilation and deletion.
    for (int i = 0; i < 10; ++i) {
        glLoadIdentity();
        record_steps(list, 3000, GL_COMPILE_AND_EXECUTE);
        assert(translation() == 3000);
        glCallList(list);
        assert(translation() == 6000);
        assert(glGetError() == GL_NO_ERROR);
    }
    glDeleteLists(list, 3);
    assert(!glIsList(list));
    const GLuint next = glGenLists(1);
    assert(next != 0);
    record_steps(next, 8000);
    glLoadIdentity();
    glCallList(next);
    assert(translation() == 8000);
    assert(glGetError() == GL_NO_ERROR);

    // Feedback reports clip W. Replaying a recorded vertex must preserve
    // the original homogeneous coordinates, including a non-unit W.
    glLoadIdentity();
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glNewList(next, GL_COMPILE);
    glBegin(GL_POINTS);
    glVertex4f(1, 0, 0, 4);
    glEnd();
    glEndList();
    GLfloat feedback[13]{};
    glFeedbackBuffer(13, GL_4D_COLOR_TEXTURE, feedback);
    glRenderMode(GL_FEEDBACK);
    glCallList(next);
    assert(glRenderMode(GL_RENDER) == 13);
    assert(feedback[0] == GL_POINT_TOKEN && feedback[4] == 4.0f);
    assert(glGetError() == GL_NO_ERROR);
}
