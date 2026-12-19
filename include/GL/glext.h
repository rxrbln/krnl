// Standard <GL/glext.h> OpenGL extension constants and function pointer typedefs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <GL/gl.h>

#ifdef __cplusplus
extern "C" {
#endif

// GL_EXT_compiled_vertex_array
#define GL_EXT_compiled_vertex_array 1
typedef void (APIENTRY *PFNGLLOCKARRAYSEXTPROC)(GLint first, GLsizei count);
typedef void (APIENTRY *PFNGLUNLOCKARRAYSEXTPROC)(void);

// GL_ARB_multitexture
#define GL_ARB_multitexture      1
#define GL_TEXTURE0_ARB          0x84C0u
#define GL_TEXTURE1_ARB          0x84C1u
#define GL_TEXTURE2_ARB          0x84C2u
#define GL_TEXTURE3_ARB          0x84C3u
#define GL_ACTIVE_TEXTURE_ARB    0x84E0u
#define GL_CLIENT_ACTIVE_TEXTURE_ARB 0x84E1u
#define GL_MAX_TEXTURE_UNITS_ARB 0x84E2u

// GL_ARB_texture_env_combine
#define GL_ARB_texture_env_combine 1
#define GL_COMBINE_ARB           0x8570u
#define GL_COMBINE_RGB_ARB       0x8571u
#define GL_COMBINE_ALPHA_ARB     0x8572u
#define GL_SOURCE0_RGB_ARB       0x8580u
#define GL_SOURCE1_RGB_ARB       0x8581u
#define GL_SOURCE2_RGB_ARB       0x8582u
#define GL_SOURCE0_ALPHA_ARB     0x8588u
#define GL_SOURCE1_ALPHA_ARB     0x8589u
#define GL_SOURCE2_ALPHA_ARB     0x858Au
#define GL_OPERAND0_RGB_ARB      0x8590u
#define GL_OPERAND1_RGB_ARB      0x8591u
#define GL_OPERAND2_RGB_ARB      0x8592u
#define GL_OPERAND0_ALPHA_ARB    0x8598u
#define GL_OPERAND1_ALPHA_ARB    0x8599u
#define GL_OPERAND2_ALPHA_ARB    0x859Au
#define GL_RGB_SCALE_ARB         0x8573u
#define GL_ADD_SIGNED_ARB        0x8574u
#define GL_INTERPOLATE_ARB       0x8575u
#define GL_SUBTRACT_ARB          0x84E7u
#define GL_CONSTANT_ARB          0x8576u
#define GL_PRIMARY_COLOR_ARB     0x8577u
#define GL_PREVIOUS_ARB          0x8578u

// GL_ARB_vertex_buffer_object
#define GL_ARB_vertex_buffer_object  1
#define GL_ARRAY_BUFFER_ARB          0x8892u
#define GL_ELEMENT_ARRAY_BUFFER_ARB  0x8893u
#define GL_READ_ONLY_ARB             0x88B8u
#define GL_WRITE_ONLY_ARB            0x88B9u
#define GL_READ_WRITE_ARB            0x88BAu
#define GL_STREAM_DRAW_ARB           0x88E0u
#define GL_STATIC_DRAW_ARB           0x88E4u
#define GL_DYNAMIC_DRAW_ARB          0x88E8u
#define GL_BUFFER_SIZE_ARB           0x8764u
#define GL_BUFFER_USAGE_ARB          0x8765u

// GL_EXT_draw_range_elements
#define GL_MAX_ELEMENTS_VERTICES_EXT 0x80E8u
#define GL_MAX_ELEMENTS_INDICES_EXT  0x80E9u

// GL_EXT_texture_compression_s3tc / ARB_texture_compression
#define GL_COMPRESSED_RGB_S3TC_DXT1_EXT  0x83F0u
#define GL_COMPRESSED_RGBA_S3TC_DXT1_EXT 0x83F1u
#define GL_COMPRESSED_RGBA_S3TC_DXT3_EXT 0x83F2u
#define GL_COMPRESSED_RGBA_S3TC_DXT5_EXT 0x83F3u

// GL_NV_texture_env_combine4 / GL_EXT_bgra / GL_SGIS_generate_mipmap
#define GL_BGR_EXT                       0x80E0u
#define GL_BGRA_EXT                      0x80E1u
#define GL_CLAMP_TO_EDGE_SGIS            0x812Fu
#define GL_GENERATE_MIPMAP_SGIS          0x8191u

typedef ptrdiff_t GLintptrARB;
typedef ptrdiff_t GLsizeiptrARB;

typedef void (APIENTRY *PFNGLACTIVETEXTUREARBPROC)(GLenum texture);
typedef void (APIENTRY *PFNGLCLIENTACTIVETEXTUREARBPROC)(GLenum texture);
typedef void (APIENTRY *PFNGLMULTITEXCOORD2FARBPROC)(GLenum target, GLfloat s, GLfloat t);
typedef void (APIENTRY *PFNGLMULTITEXCOORD2FVARBPROC)(GLenum target, const GLfloat* v);
typedef void (APIENTRY *PFNGLDRAWRANGEELEMENTSEXTPROC)(GLenum mode, GLuint start, GLuint end,
                                                       GLsizei count, GLenum type, const GLvoid* indices);
typedef void (APIENTRY *PFNGLGENBUFFERSARBPROC)(GLsizei n, GLuint* buffers);
typedef void (APIENTRY *PFNGLDELETEBUFFERSARBPROC)(GLsizei n, const GLuint* buffers);
typedef void (APIENTRY *PFNGLBINDBUFFERARBPROC)(GLenum target, GLuint buffer);
typedef void (APIENTRY *PFNGLBUFFERDATAARBPROC)(GLenum target, GLsizeiptrARB size, const GLvoid* data, GLenum usage);
typedef void (APIENTRY *PFNGLBUFFERSUBDATAARBPROC)(GLenum target, GLintptrARB offset, GLsizeiptrARB size, const GLvoid* data);
typedef GLvoid* (APIENTRY *PFNGLMAPBUFFERARBPROC)(GLenum target, GLenum access);
typedef GLboolean (APIENTRY *PFNGLUNMAPBUFFERARBPROC)(GLenum target);
typedef GLboolean (APIENTRY *PFNGLISBUFFERARBPROC)(GLuint buffer);
typedef void (APIENTRY *PFNGLGENERATEMIPMAPPROC)(GLenum target);
typedef void (APIENTRY *PFNGLCOMPRESSEDTEXIMAGE2DPROC)(GLenum target, GLint level, GLenum internalformat,
                                                       GLsizei width, GLsizei height, GLint border,
                                                       GLsizei imageSize, const GLvoid* data);
typedef void (APIENTRY *PFNGLGENPROGRAMSARBPROC)(GLsizei n, GLuint* programs);
typedef void (APIENTRY *PFNGLDELETEPROGRAMSARBPROC)(GLsizei n, const GLuint* programs);
typedef void (APIENTRY *PFNGLBINDPROGRAMARBPROC)(GLenum target, GLuint program);
typedef GLboolean (APIENTRY *PFNGLISPROGRAMARBPROC)(GLuint program);
typedef void (APIENTRY *PFNGLPROGRAMSTRINGARBPROC)(GLenum target, GLenum format, GLsizei len, const GLvoid* string);
typedef void (APIENTRY *PFNGLPROGRAMENVPARAMETER4FARBPROC)(GLenum target, GLuint index, GLfloat x, GLfloat y, GLfloat z, GLfloat w);
typedef void (APIENTRY *PFNGLPROGRAMENVPARAMETER4FVARBPROC)(GLenum target, GLuint index, const GLfloat* params);
typedef void (APIENTRY *PFNGLPROGRAMLOCALPARAMETER4FARBPROC)(GLenum target, GLuint index, GLfloat x, GLfloat y, GLfloat z, GLfloat w);
typedef void (APIENTRY *PFNGLPROGRAMLOCALPARAMETER4FVARBPROC)(GLenum target, GLuint index, const GLfloat* params);
typedef void (APIENTRY *PFNGLENABLEVERTEXATTRIBARRAYARBPROC)(GLuint index);
typedef void (APIENTRY *PFNGLDISABLEVERTEXATTRIBARRAYARBPROC)(GLuint index);
typedef void (APIENTRY *PFNGLVERTEXATTRIBPOINTERARBPROC)(GLuint index, GLint size, GLenum type,
                                                         GLboolean normalized, GLsizei stride, const GLvoid* pointer);

#ifdef __cplusplus
} // extern "C"
#endif
