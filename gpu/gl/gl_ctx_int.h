// Internal helpers shared across gl_ctx.cc, gl_state.cc, gl_tex.cc, and gl_draw.cc
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "gl/gl_int.h"
#include "core/util/bc.h"
#include "core/mem.h"
#include "core/util/sw_fmt.h"
#include "core/vec.h"

float max_point_size();
uint32_t max_tex_size();
uint32_t max_tex_3d_size();
uint32_t max_rect_size();

namespace glint {

extern gpu::Vec<DisplayList>* g_dlists;
void set_gl_cap(GLenum cap, bool en, const char* where = __builtin_FUNCTION());
float clamp01(float f);
bool tex_matrix_ok();
int prog_matrix(GLenum mode);
uint32_t mat_group();
Mat4& cur_matrix();
XformVert xform_vert(const Mat4& mvp, const GlImmVert& v);
void submit_xform_tri(XformVert a, XformVert b, XformVert c);
void submit_model_line(const GlImmVert& a, const GlImmVert& b);
void submit_model_point(const GlImmVert& a);
void upload_tex_subrect(uint32_t gem_handle, uint32_t level, uint8_t tex_fmt, GLenum base,
                        uint32_t xoff, uint32_t yoff,
                        uint32_t w, uint32_t h, GLenum format, GLenum type, const void* pixels,
                        bool use_pixel_store = true);
void push_window(const GlContext& g);
void ensure_z24s8();
bool read_class_ok(abi::PipeFmt f);
GlTexture* sub_rect_tex(GLenum target, GLint level, GLint xoffset, GLint yoffset, GLsizei width, GLsizei height);
GlTexture* pipe2d_sub_args(uint32_t k, uint32_t face, GLint level, GLint xoffset, GLint yoffset, GLsizei width,
                           GLsizei height);
void copy_sub_1d_array(GLint level, GLint xoffset, GLint layer, GLint x, GLint y, GLsizei width, GLsizei height);
void copy_to_pipe(GlTexture& t, uint32_t l, uint32_t layer, GLint xoffset, GLint yoffset, GLint x, GLint y,
                  GLsizei width, GLsizei height);
void copy_depth_12(GlTexture& t, uint32_t l, GLint xoffset, GLint yoffset, GLint x, GLint y, GLsizei width,
                   GLsizei height);
GlBuffer* target_buf(GLenum target, uint32_t* id = nullptr);
void release_list(DisplayList& dl);
DisplayList* dlist(GLuint list);
bool dlists_reserve(size_t count);
GlImmVert fetch_va_vert(GLint idx);
const uint8_t* resolve_vbo_elem(const void* ptr, uint32_t vbo_id, size_t idx, size_t stride, size_t elem_bytes);

} // namespace glint
