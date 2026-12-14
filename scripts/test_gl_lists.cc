// SPDX-License-Identifier: GPL-2.0-only

// Exercise the recorder and matrix replay on the host, without a DRM device.
#include "gl/gl.h"
#include <assert.h>

static void record_steps(GLuint list, unsigned steps, GLenum mode = GL_COMPILE) {
    glNewList(list, mode);
    for (unsigned i = 0; i < steps; ++i) glTranslatef(1, 0, 0);
    glEndList();
}

static float translation() {
    GLfloat matrix[16];
    glGetFloatv(GL_MODELVIEW_MATRIX, matrix);
    return matrix[12];
}

int main() {
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    // Each name can hold a nonempty list, including names beyond the old eight.
    const GLuint first = glGenLists(64);
    assert(first != 0);
    assert(glGenLists(1) == 0);
    for (unsigned i = 0; i < 64; ++i) record_steps(first + i, i + 1);
    glCallList(first);
    glCallList(first + 63);
    assert(translation() == 65);
    glDeleteLists(first, 64);
    glLoadIdentity();

    const GLuint list = glGenLists(3);
    assert(list != 0);
    record_steps(list, 1025);
    assert(translation() == 0);
    glCallList(list);
    assert(translation() == 1025);

    // A failed replacement must neither publish a prefix nor lose the old recording.
    record_steps(list, 10000);
    assert(glGetError() == GL_OUT_OF_MEMORY);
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
}
