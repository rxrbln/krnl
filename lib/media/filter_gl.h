// Generic OpenGL 3.3+ Fragment / OpenGL 4.3+ Compute post-processing upscaling filter backend
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/filter.h"
#include <GL/gl.h>

#include <cstring>
#include <string>

namespace media {

// Generic, reusable OpenGL post-processing filter (works on krnl's libGL and standard OpenGL 3.3/4.3).
// Runs EPX, CRT, Nearest, Linear, or any custom GLSL fragment/compute shader on GPU hardware
// or transparently through gpu-srv's Rivr native CPU JIT.
class GlVideoFilter {
public:
    GlVideoFilter() = default;
    GlVideoFilter(const GlVideoFilter&) = delete;
    GlVideoFilter& operator=(const GlVideoFilter&) = delete;
    ~GlVideoFilter() { destroy(); }

    void destroy() {
        if (program_) { glDeleteProgram(program_); program_ = 0; }
        if (ubo_) { glDeleteBuffers(1, &ubo_); ubo_ = 0; }
        if (vao_) { glDeleteVertexArrays(1, &vao_); vao_ = 0; }
        if (src_tex_) { glDeleteTextures(1, &src_tex_); src_tex_ = 0; }
        src_w_ = src_h_ = 0;
        is_compute_ = false;
        ready_ = false;
    }

    bool init(const FilterSpec& spec, bool prefer_compute = false) {
        destroy();
        spec_ = spec;
        if (!spec_.active()) return false;

        const bool want_compute = (spec_.stage == FilterStage::Compute) ||
                                  (spec_.stage == FilterStage::Auto && prefer_compute);

        const char* cs_src = nullptr;
        const char* fs_src = nullptr;
        if (spec_.kind == FilterKind::CustomGlsl) {
            if (spec_.glsl_source.empty()) return false;
            if (want_compute) cs_src = spec_.glsl_source.c_str();
            else fs_src = spec_.glsl_source.c_str();
        } else if (filter_is_builtin_shader(spec_.kind)) {
            cs_src = want_compute ? filter_cs_glsl(spec_.kind) : nullptr;
            fs_src = filter_fs_glsl(spec_.kind);
        } else {
            return false;
        }

        if (cs_src && build_compute(cs_src)) {
            is_compute_ = true;
        } else if (fs_src && build_graphics(filter_vs_glsl(), fs_src)) {
            is_compute_ = false;
        } else {
            destroy();
            return false;
        }

        glGenBuffers(1, &ubo_);
        glBindBuffer(GL_UNIFORM_BUFFER, ubo_);
        glBufferData(GL_UNIFORM_BUFFER, static_cast<GLsizeiptr>(sizeof(FilterParams)), nullptr, GL_DYNAMIC_DRAW);
        glBindBuffer(GL_UNIFORM_BUFFER, 0);

        if (!is_compute_) {
            glGenVertexArrays(1, &vao_);
        }
        ready_ = true;
        return true;
    }

    bool ready() const { return ready_; }
    bool is_compute() const { return is_compute_; }
    const FilterSpec& spec() const { return spec_; }
    const std::string& last_error() const { return err_; }

    // Apply filter from an existing GL_TEXTURE_2D to either:
    //  - Compute mode: dst_tex_or_fbo is a GL_TEXTURE_2D (GL_RGBA8) bound as image2D unit 0.
    //  - Fragment mode: dst_tex_or_fbo is a GL framebuffer handle (0 = default framebuffer).
    bool apply_gl(GLuint src_tex, GLuint dst_tex_or_fbo,
                  uint32_t src_w, uint32_t src_h,
                  uint32_t dst_w, uint32_t dst_h,
                  uint32_t dst_x = 0, uint32_t dst_y = 0,
                  uint32_t frame_index = 0, bool flip_y = false) {
        if (!ready_ || !src_tex || !src_w || !src_h || !dst_w || !dst_h) return false;
        FilterParams fp = make_filter_params(spec_, src_w, src_h, dst_w, dst_h,
                                             dst_x, dst_y, dst_w, dst_h, dst_x, dst_y,
                                             src_w, src_h, flip_y);
        if (!spec_.has_params && spec_.kind == FilterKind::CustomGlsl) fp.p3 = static_cast<float>(frame_index);

        glBindBuffer(GL_UNIFORM_BUFFER, ubo_);
        glBufferSubData(GL_UNIFORM_BUFFER, 0, static_cast<GLsizeiptr>(sizeof(FilterParams)), &fp);
        glBindBufferBase(GL_UNIFORM_BUFFER, 0, ubo_);

        glUseProgram(program_);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, src_tex);
        const GLint filter = spec_.linear_src ? GL_LINEAR : GL_NEAREST;
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filter);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filter);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

        if (is_compute_) {
            if (!dst_tex_or_fbo) return false;
            glBindImageTexture(0, dst_tex_or_fbo, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA8);
            const GLuint gx = (dst_w + 7u) / 8u;
            const GLuint gy = (dst_h + 7u) / 8u;
            glDispatchCompute(gx, gy, 1u);
            glMemoryBarrier(GL_SHADER_IMAGE_ACCESS_BARRIER_BIT | GL_TEXTURE_FETCH_BARRIER_BIT);
            return true;
        }

        glBindFramebuffer(GL_FRAMEBUFFER, dst_tex_or_fbo);
        glViewport(static_cast<GLint>(dst_x), static_cast<GLint>(dst_y),
                   static_cast<GLsizei>(dst_w), static_cast<GLsizei>(dst_h));
        glDisable(GL_DEPTH_TEST);
        glDisable(GL_BLEND);
        glDisable(GL_CULL_FACE);
        glBindVertexArray(vao_);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        glBindVertexArray(0);
        return true;
    }

    // Uploads CPU pixels (Rgba8 or Bgra8) into an internal GL texture and runs the filter into dst_tex_or_fbo.
    bool apply_pixels(const FilterSurface& src, GLuint dst_tex_or_fbo,
                      uint32_t dst_w, uint32_t dst_h,
                      uint32_t dst_x = 0, uint32_t dst_y = 0,
                      uint32_t frame_index = 0, bool flip_y = false) {
        if (!ready_ || !src.valid()) return false;
        const GLenum gl_fmt = src.format == FilterPixelFmt::Bgra8 ? GL_BGRA : GL_RGBA;
        const GLenum gl_type = src.format == FilterPixelFmt::Rgb565 ? GL_UNSIGNED_SHORT_5_6_5
                             : src.format == FilterPixelFmt::Xrgb1555 ? GL_UNSIGNED_SHORT_1_5_5_5_REV
                             : GL_UNSIGNED_BYTE;
        const GLenum upload_fmt = src.format == FilterPixelFmt::Rgb565 ? GL_RGB : gl_fmt;

        const uint32_t bpp = src.bpp();
        const uint32_t tight_row = src.width * bpp;
        const uint32_t pitch = src.pitch ? src.pitch : tight_row;
        if (pitch < tight_row) return false;

        std::vector<uint8_t> packed;
        const uint8_t* upload_ptr = src.data;
        GLint unpack_row_len = 0;
        if (pitch != tight_row) {
            if ((pitch % bpp) == 0u) {
                unpack_row_len = static_cast<GLint>(pitch / bpp);
            } else {
                packed.resize(static_cast<size_t>(tight_row) * src.height);
                for (uint32_t y = 0; y < src.height; ++y) {
                    std::memcpy(packed.data() + static_cast<size_t>(y) * tight_row,
                                src.data + static_cast<size_t>(y) * pitch, tight_row);
                }
                upload_ptr = packed.data();
            }
        }

        if (!src_tex_) glGenTextures(1, &src_tex_);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, src_tex_);
        GLint prev_unpack_align = 4;
        GLint prev_unpack_row_len = 0;
        glGetIntegerv(GL_UNPACK_ALIGNMENT, &prev_unpack_align);
        glGetIntegerv(GL_UNPACK_ROW_LENGTH, &prev_unpack_row_len);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glPixelStorei(GL_UNPACK_ROW_LENGTH, unpack_row_len);
        if (src_w_ != src.width || src_h_ != src.height) {
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, static_cast<GLsizei>(src.width), static_cast<GLsizei>(src.height),
                         0, upload_fmt, gl_type, upload_ptr);
            src_w_ = src.width;
            src_h_ = src.height;
        } else {
            glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, static_cast<GLsizei>(src.width), static_cast<GLsizei>(src.height),
                            upload_fmt, gl_type, upload_ptr);
        }
        glPixelStorei(GL_UNPACK_ALIGNMENT, prev_unpack_align);
        glPixelStorei(GL_UNPACK_ROW_LENGTH, prev_unpack_row_len);
        return apply_gl(src_tex_, dst_tex_or_fbo, src.width, src.height, dst_w, dst_h, dst_x, dst_y, frame_index, flip_y);
    }

private:
    GLuint compile_stage(GLenum stage, const char* src) {
        GLuint sh = glCreateShader(stage);
        if (!sh) return 0;
        glShaderSource(sh, 1, &src, nullptr);
        glCompileShader(sh);
        GLint ok = 0;
        glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
        if (!ok) {
            char log[512]{};
            GLsizei len = 0;
            glGetShaderInfoLog(sh, sizeof(log) - 1, &len, log);
            err_.assign(log, static_cast<size_t>(len));
            glDeleteShader(sh);
            return 0;
        }
        return sh;
    }

    bool link_program(GLuint s0, GLuint s1) {
        program_ = glCreateProgram();
        if (!program_) return false;
        glAttachShader(program_, s0);
        if (s1) glAttachShader(program_, s1);
        glLinkProgram(program_);
        GLint ok = 0;
        glGetProgramiv(program_, GL_LINK_STATUS, &ok);
        if (!ok) {
            char log[512]{};
            GLsizei len = 0;
            glGetProgramInfoLog(program_, sizeof(log) - 1, &len, log);
            err_.assign(log, static_cast<size_t>(len));
            glDeleteProgram(program_);
            program_ = 0;
            return false;
        }
        const GLuint ubo_idx = glGetUniformBlockIndex(program_, "PostProc");
        if (ubo_idx != GL_INVALID_INDEX) glUniformBlockBinding(program_, ubo_idx, 0);
        glUseProgram(program_);
        const GLint src_loc = glGetUniformLocation(program_, "u_src");
        if (src_loc >= 0) glUniform1i(src_loc, 0);
        glUseProgram(0);
        return true;
    }

    bool build_compute(const char* cs_src) {
        GLuint cs = compile_stage(GL_COMPUTE_SHADER, cs_src);
        if (!cs) return false;
        const bool ok = link_program(cs, 0);
        glDeleteShader(cs);
        return ok;
    }

    bool build_graphics(const char* vs_src, const char* fs_src) {
        GLuint vs = compile_stage(GL_VERTEX_SHADER, vs_src);
        if (!vs) return false;
        GLuint fs = compile_stage(GL_FRAGMENT_SHADER, fs_src);
        if (!fs) { glDeleteShader(vs); return false; }
        const bool ok = link_program(vs, fs);
        glDeleteShader(vs);
        glDeleteShader(fs);
        return ok;
    }

    FilterSpec  spec_{};
    GLuint      program_ = 0;
    GLuint      ubo_ = 0;
    GLuint      vao_ = 0;
    GLuint      src_tex_ = 0;
    uint32_t    src_w_ = 0, src_h_ = 0;
    bool        is_compute_ = false;
    bool        ready_ = false;
    std::string err_;
};

} // namespace media
