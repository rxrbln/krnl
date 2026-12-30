// Browser / compositor workload verification & micro-benchmarks on libGL + sw_pipe:
// 2D quad blit, premultiplied & straight alpha blending, scissor clipping, glTexSubImage2D (RGBA8/R8/RG8),
// glBlitFramebuffer (1:1 & vertical-flip) / glCopyTexSubImage2D FBO ping-pong, GLSL 3.30 SDF fwidth + atan2,
// and OpenGL 4.3 glDispatchCompute (shared memory + barrier() Gaussian blur on RGBA8 & YUV R8->RGBA8).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

void test_browser_gpu(bool bench = false) {
    HwScope hw;
    const auto now_us = []() -> double {
        return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now().time_since_epoch()).count();
    };

    // 1. glTexSubImage2D fast paths (R8, RG8, RGBA8) — bulk tightly-packed & strided sub-rect + R8 JIT sampling
    {
        constexpr uint32_t W = 64, H = 64;
        std::vector<uint8_t> r8_src(W * H), r8_got(W * H);
        std::vector<uint8_t> rg8_src(W * H * 2), rg8_got(W * H * 2);
        std::vector<uint8_t> rgba_src(W * H * 4), rgba_got(W * H * 4);
        for (uint32_t y = 0; y < H; ++y) {
            for (uint32_t x = 0; x < W; ++x) {
                r8_src[y * W + x] = static_cast<uint8_t>((x * 3 + y * 5) & 0xff);
                rg8_src[(y * W + x) * 2 + 0] = static_cast<uint8_t>(x * 4);
                rg8_src[(y * W + x) * 2 + 1] = static_cast<uint8_t>(y * 4);
                rgba_src[(y * W + x) * 4 + 0] = static_cast<uint8_t>(x * 4);
                rgba_src[(y * W + x) * 4 + 1] = static_cast<uint8_t>(y * 4);
                rgba_src[(y * W + x) * 4 + 2] = static_cast<uint8_t>((x + y) * 2);
                rgba_src[(y * W + x) * 4 + 3] = 255;
            }
        }
        GLuint tex[3] = {};
        glGenTextures(3, tex);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);

        const double t0 = now_us();
        glBindTexture(GL_TEXTURE_2D, tex[0]);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, W, H, 0, GL_RED, GL_UNSIGNED_BYTE, nullptr);
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, W, H, GL_RED, GL_UNSIGNED_BYTE, r8_src.data());

        // Strided sub-rect update into R8 (glyph atlas tile upload pattern)
        std::vector<uint8_t> tile(32 * 16, 0);
        for (uint32_t y = 0; y < 16; ++y)
            for (uint32_t x = 0; x < 16; ++x) tile[y * 32 + x] = static_cast<uint8_t>(200 - x * 4 + y);
        glPixelStorei(GL_UNPACK_ROW_LENGTH, 32);
        glTexSubImage2D(GL_TEXTURE_2D, 0, 8, 12, 16, 16, GL_RED, GL_UNSIGNED_BYTE, tile.data());
        glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
        for (uint32_t y = 0; y < 16; ++y)
            for (uint32_t x = 0; x < 16; ++x) r8_src[(12 + y) * W + (8 + x)] = tile[y * 32 + x];

        glBindTexture(GL_TEXTURE_2D, tex[1]);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RG8, W, H, 0, GL_RG, GL_UNSIGNED_BYTE, rg8_src.data());

        glBindTexture(GL_TEXTURE_2D, tex[2]);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, W, H, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, W, H, GL_RGBA, GL_UNSIGNED_BYTE, rgba_src.data());
        flush_cs();
        const double t1 = now_us();

        glBindTexture(GL_TEXTURE_2D, tex[0]);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RED, GL_UNSIGNED_BYTE, r8_got.data());
        CHECK(r8_got == r8_src);
        glBindTexture(GL_TEXTURE_2D, tex[1]);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RG, GL_UNSIGNED_BYTE, rg8_got.data());
        CHECK(rg8_got == rg8_src);
        glBindTexture(GL_TEXTURE_2D, tex[2]);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba_got.data());
        CHECK(rgba_got == rgba_src);

        // Sample R8 texture through shader (exercises JIT R8 2D sampler + {R,0,0,1} swizzle)
        const GLuint p = program(
            "#version 150\n"
            "in vec2 pos;\n"
            "in vec2 uv;\n"
            "out vec2 v_uv;\n"
            "void main() { v_uv = uv; gl_Position = vec4(pos, 0.0, 1.0); }\n",
            "#version 150\n"
            "uniform sampler2D u_tex;\n"
            "in vec2 v_uv;\n"
            "out vec4 frag;\n"
            "void main() { vec4 t = texture(u_tex, v_uv); frag = vec4(t.r, t.g, t.b, t.a); }\n",
            "pos");
        const GLint uv_loc = glGetAttribLocation(p, "uv");
        CHECK(uv_loc >= 0);
        const float quad[24] = {
            -1, -1, 0, 0,   1, -1, 1, 0,   1, 1, 1, 1,
            -1, -1, 0, 0,   1,  1, 1, 1,  -1, 1, 0, 1,
        };
        GLuint vbo = 0;
        glGenBuffers(1, &vbo);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        glBufferData(GL_ARRAY_BUFFER, sizeof(quad), quad, GL_STREAM_DRAW);
        glEnableVertexAttribArray(0);
        glEnableVertexAttribArray(static_cast<GLuint>(uv_loc));
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 16, reinterpret_cast<const void*>(0));
        glVertexAttribPointer(static_cast<GLuint>(uv_loc), 2, GL_FLOAT, GL_FALSE, 16, reinterpret_cast<const void*>(8));
        glViewport(0, 0, kW, kH);
        glUseProgram(p);
        glUniform1i(glGetUniformLocation(p, "u_tex"), 0);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, tex[0]);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glDrawArrays(GL_TRIANGLES, 0, 6);
        std::vector<uint8_t> fb(kW * kH * 4);
        glReadPixels(0, 0, kW, kH, GL_RGBA, GL_UNSIGNED_BYTE, fb.data());
        bool r8_ok = true;
        for (uint32_t y = 0; y < kH; ++y)
            for (uint32_t x = 0; x < kW; ++x) {
                const uint8_t* px = &fb[(y * kW + x) * 4];
                if (px[0] != r8_src[y * W + x] || px[1] != 0 || px[2] != 0 || px[3] != 255) r8_ok = false;
            }
        CHECK(r8_ok);
        if (bench) std::printf("browser texSubImage2D (R8+RG8+RGBA8 64x64): %.1f us\n", t1 - t0);

        glDisableVertexAttribArray(0);
        glDisableVertexAttribArray(static_cast<GLuint>(uv_loc));
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glDeleteBuffers(1, &vbo);
        glUseProgram(0);
        glDeleteProgram(p);
        glDeleteTextures(3, tex);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
        glPixelStorei(GL_PACK_ALIGNMENT, 4);
    }

    // 2. 2D quad premultiplied & straight alpha blending + scissor rejection + GL_STREAM_DRAW reuse
    {
        const GLuint p = program(
            "#version 150\n"
            "in vec2 pos;\n"
            "in vec4 col;\n"
            "out vec4 v_col;\n"
            "void main() { v_col = col; gl_Position = vec4(pos, 0.0, 1.0); }\n",
            "#version 150\n"
            "in vec4 v_col;\n"
            "out vec4 frag;\n"
            "void main() { frag = v_col; }\n",
            "pos");
        const GLint col_loc = glGetAttribLocation(p, "col");
        CHECK(col_loc >= 0);
        GLuint fbo = 0, rt = 0, vbo = 0;
        glGenFramebuffers(1, &fbo);
        glGenTextures(1, &rt);
        glBindTexture(GL_TEXTURE_2D, rt);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, kW, kH, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glBindFramebuffer(GL_FRAMEBUFFER, fbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, rt, 0);
        CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);

        glViewport(0, 0, kW, kH);
        glClearColor(0.2f, 0.4f, 0.8f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        glUseProgram(p);
        glGenBuffers(1, &vbo);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        glEnableVertexAttribArray(0);
        glEnableVertexAttribArray(static_cast<GLuint>(col_loc));
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 24, reinterpret_cast<const void*>(0));
        glVertexAttribPointer(static_cast<GLuint>(col_loc), 4, GL_FLOAT, GL_FALSE, 24, reinterpret_cast<const void*>(8));

        // Premultiplied quad (r=0.5, g=0.25, b=0.0, a=0.5) inside scissor [8..40, 8..40]
        const float pm_quad[36] = {
            -1, -1, 0.5f, 0.25f, 0.0f, 0.5f,   1, -1, 0.5f, 0.25f, 0.0f, 0.5f,   1, 1, 0.5f, 0.25f, 0.0f, 0.5f,
            -1, -1, 0.5f, 0.25f, 0.0f, 0.5f,   1,  1, 0.5f, 0.25f, 0.0f, 0.5f,  -1, 1, 0.5f, 0.25f, 0.0f, 0.5f,
        };
        glEnable(GL_SCISSOR_TEST);
        glScissor(8, 8, 32, 32);
        glEnable(GL_BLEND);
        glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
        glBufferData(GL_ARRAY_BUFFER, sizeof(pm_quad), pm_quad, GL_STREAM_DRAW);
        glDrawArrays(GL_TRIANGLES, 0, 6);

        // Quad completely outside scissor (must be rejected cleanly without modifying any pixel)
        const float oob_quad[36] = {
            0.5f, 0.5f, 1, 0, 0, 1,   1, 0.5f, 1, 0, 0, 1,   1, 1, 1, 0, 0, 1,
            0.5f, 0.5f, 1, 0, 0, 1,   1, 1,    1, 0, 0, 1,   0.5f, 1, 1, 0, 0, 1,
        };
        glBufferData(GL_ARRAY_BUFFER, sizeof(oob_quad), oob_quad, GL_STREAM_DRAW);
        glDrawArrays(GL_TRIANGLES, 0, 6);

        // Straight alpha quad over [16..32, 16..32]
        glScissor(16, 16, 16, 16);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        const float sa_quad[36] = {
            -1, -1, 1.0f, 0.0f, 0.0f, 0.5f,   1, -1, 1.0f, 0.0f, 0.0f, 0.5f,   1, 1, 1.0f, 0.0f, 0.0f, 0.5f,
            -1, -1, 1.0f, 0.0f, 0.0f, 0.5f,   1,  1, 1.0f, 0.0f, 0.0f, 0.5f,  -1, 1, 1.0f, 0.0f, 0.0f, 0.5f,
        };
        glBufferData(GL_ARRAY_BUFFER, sizeof(sa_quad), sa_quad, GL_STREAM_DRAW);
        glDrawArrays(GL_TRIANGLES, 0, 6);

        std::vector<uint8_t> out(kW * kH * 4);
        glReadPixels(0, 0, kW, kH, GL_RGBA, GL_UNSIGNED_BYTE, out.data());
        auto near_u8 = [](uint8_t a, int b) { return std::abs(int(a) - b) <= 2; };
        // Outside scissor: untouched clear color (51, 102, 204, 255)
        const uint8_t* p_bg = &out[(50 * kW + 50) * 4];
        CHECK(near_u8(p_bg[0], 51) && near_u8(p_bg[1], 102) && near_u8(p_bg[2], 204) && p_bg[3] == 255);
        // Premultiplied region: (0.5 + 0.2*0.5, 0.25 + 0.4*0.5, 0 + 0.8*0.5) = (0.6, 0.45, 0.4) -> (153, 115, 102)
        const uint8_t* p_pm = &out[(10 * kW + 10) * 4];
        CHECK(near_u8(p_pm[0], 153) && near_u8(p_pm[1], 115) && near_u8(p_pm[2], 102) && p_pm[3] == 255);
        // Straight alpha over premultiplied: (1*0.5 + 0.6*0.5, 0.45*0.5, 0.4*0.5) = (0.8, 0.225, 0.2) -> (204, 57, 51)
        const uint8_t* p_sa = &out[(20 * kW + 20) * 4];
        CHECK(near_u8(p_sa[0], 204) && near_u8(p_sa[1], 57) && near_u8(p_sa[2], 51));

        glDisable(GL_BLEND);
        glBlendFunc(GL_ONE, GL_ZERO);
        glDisable(GL_SCISSOR_TEST);
        glScissor(0, 0, kW, kH);
        glDisableVertexAttribArray(0);
        glDisableVertexAttribArray(static_cast<GLuint>(col_loc));
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glDeleteBuffers(1, &vbo);
        glUseProgram(0);
        glDeleteProgram(p);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glDeleteFramebuffers(1, &fbo);
        glDeleteTextures(1, &rt);
    }

    // 3. glBlitFramebuffer (1:1 straight & vertical-flip on RGBA8 & R8) + glCopyTexSubImage2D ping-pong
    {
        GLuint fbo[2] = {}, tex[3] = {};
        glGenFramebuffers(2, fbo);
        glGenTextures(3, tex);
        std::vector<uint8_t> src(kW * kH * 4), got(kW * kH * 4);
        for (uint32_t y = 0; y < kH; ++y)
            for (uint32_t x = 0; x < kW; ++x) {
                src[(y * kW + x) * 4 + 0] = static_cast<uint8_t>(x * 4);
                src[(y * kW + x) * 4 + 1] = static_cast<uint8_t>(y * 4);
                src[(y * kW + x) * 4 + 2] = static_cast<uint8_t>((x ^ y) * 3);
                src[(y * kW + x) * 4 + 3] = 255;
            }
        for (int i = 0; i < 3; ++i) {
            glBindTexture(GL_TEXTURE_2D, tex[i]);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, kW, kH, 0, GL_RGBA, GL_UNSIGNED_BYTE, i == 0 ? src.data() : nullptr);
        }
        glBindFramebuffer(GL_READ_FRAMEBUFFER, fbo[0]);
        glFramebufferTexture2D(GL_READ_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex[0], 0);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, fbo[1]);
        glFramebufferTexture2D(GL_DRAW_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex[1], 0);

        const double t0 = now_us();
        // Straight 1:1 blit FBO0 -> FBO1
        glBlitFramebuffer(0, 0, kW, kH, 0, 0, kW, kH, GL_COLOR_BUFFER_BIT, GL_NEAREST);
        glBindFramebuffer(GL_READ_FRAMEBUFFER, fbo[1]);
        glReadPixels(0, 0, kW, kH, GL_RGBA, GL_UNSIGNED_BYTE, got.data());
        CHECK(got == src);

        // Vertical-flip 1:1 blit FBO0 -> FBO1 (WebGL FBO -> screen orientation)
        glBindFramebuffer(GL_READ_FRAMEBUFFER, fbo[0]);
        glBlitFramebuffer(0, 0, kW, kH, 0, kH, kW, 0, GL_COLOR_BUFFER_BIT, GL_NEAREST);
        glBindFramebuffer(GL_READ_FRAMEBUFFER, fbo[1]);
        glReadPixels(0, 0, kW, kH, GL_RGBA, GL_UNSIGNED_BYTE, got.data());
        bool vflip_ok = true;
        for (uint32_t y = 0; y < kH; ++y)
            if (std::memcmp(&got[y * kW * 4], &src[(kH - 1 - y) * kW * 4], kW * 4) != 0) vflip_ok = false;
        CHECK(vflip_ok);

        // FBO ping-pong via glCopyTexSubImage2D (backdrop-filter blur pattern)
        glBindFramebuffer(GL_READ_FRAMEBUFFER, fbo[0]);
        glBindTexture(GL_TEXTURE_2D, tex[2]);
        glCopyTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 0, 0, kW, kH);
        flush_cs();
        const double t1 = now_us();
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, got.data());
        CHECK(got == src);
        if (bench) std::printf("browser FBO blit+vflip+copyTexSubImage (64x64): %.1f us\n", t1 - t0);

        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glDeleteFramebuffers(2, fbo);
        glDeleteTextures(3, tex);
    }

    // 4. GLSL SDF rounded-rect + conic gradient shader (fwidth, smoothstep, clamp, mix, length, max, min, atan(y,x))
    {
        const GLuint p = program(
            "#version 150\n"
            "in vec2 pos;\n"
            "out vec2 v_px;\n"
            "void main() { v_px = (pos * 0.5 + 0.5) * 64.0; gl_Position = vec4(pos, 0.0, 1.0); }\n",
            "#version 150\n"
            "in vec2 v_px;\n"
            "out vec4 frag;\n"
            "float sdRoundBox(vec2 p, vec2 b, float r) {\n"
            "    vec2 q = abs(p) - b + vec2(r);\n"
            "    return min(max(q.x, q.y), 0.0) + length(max(q, 0.0)) - r;\n"
            "}\n"
            "void main() {\n"
            "    vec2 c = v_px - vec2(32.0, 32.0);\n"
            "    float d = sdRoundBox(c, vec2(20.0, 16.0), 6.0);\n"
            "    float aa = max(fwidth(d), 0.5);\n"
            "    float fill = 1.0 - smoothstep(-aa, aa, d);\n"
            "    float ang = (atan(c.y, c.x) + 3.14159265) / 6.2831853;\n"
            "    vec3 col = mix(vec3(0.0, 0.0, 0.0), vec3(clamp(ang, 0.0, 1.0), 1.0 - fill * 0.2, 0.5), fill);\n"
            "    frag = vec4(col, fill);\n"
            "}\n",
            "pos");
        const float quad[12] = {-1, -1, 1, -1, 1, 1, -1, -1, 1, 1, -1, 1};
        GLuint vbo = 0;
        glGenBuffers(1, &vbo);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        glBufferData(GL_ARRAY_BUFFER, sizeof(quad), quad, GL_STREAM_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 8, nullptr);
        glViewport(0, 0, kW, kH);
        glUseProgram(p);
        const double t0 = now_us();
        glDrawArrays(GL_TRIANGLES, 0, 6);
        flush_cs();
        const double t1 = now_us();
        std::vector<uint8_t> fb(kW * kH * 4);
        glReadPixels(0, 0, kW, kH, GL_RGBA, GL_UNSIGNED_BYTE, fb.data());
        // Center (32, 32): well inside SDF -> fill == 1.0 -> alpha == 255
        CHECK(fb[(32 * kW + 32) * 4 + 3] == 255);
        // Corner (2, 2): well outside SDF -> fill == 0.0 -> alpha == 0
        CHECK(fb[(2 * kW + 2) * 4 + 3] == 0);
        // Rounded corner outside arc (12, 16): box corner is (12,16), r=6 -> dist from (18,22) is sqrt(72)-6 = 2.48 -> outside
        CHECK(fb[(16 * kW + 12) * 4 + 3] == 0);
        // Conic atan(y, x) quadrants inside box: (+x, +y) has angle in (0, pi/2) -> ang in (0.5, 0.75) -> R in [128, 192]
        const uint8_t r_q1 = fb[(36 * kW + 40) * 4 + 0];
        // (-x, -y) has angle in (-pi, -pi/2) -> ang in (0.0, 0.25) -> R in [0, 64]
        const uint8_t r_q3 = fb[(28 * kW + 24) * 4 + 0];
        CHECK(r_q1 >= 128 && r_q1 <= 200 && r_q3 <= 70);
        if (bench) std::printf("browser SDF rounded-rect + fwidth + atan2 (64x64): %.1f us\n", t1 - t0);

        glDisableVertexAttribArray(0);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glDeleteBuffers(1, &vbo);
        glUseProgram(0);
        glDeleteProgram(p);
    }

    // 5. OpenGL 4.3 glDispatchCompute + shared memory + barrier() Gaussian blur (RGBA8) & YUV420 (R8->RGBA8)
    if (listed_ext("GL_ARB_compute_shader") && listed_ext("GL_ARB_shader_image_load_store") && glsl_max_version() >= 430) {
        // 5a: 64x64 RGBA8 horizontal 5-tap Gaussian blur with shared workgroup tile + barrier() (8x8 = 64 workgroups -> parallel SMP!)
        constexpr uint32_t W = 64, H = 64;
        const GLuint blur_p = compute_program(
            "#version 430 core\n"
            "layout(local_size_x = 8, local_size_y = 8) in;\n"
            "layout(rgba8, binding = 0) readonly uniform image2D u_src;\n"
            "layout(rgba8, binding = 1) writeonly uniform image2D u_dst;\n"
            "shared vec4 s_tile[8][12];\n"
            "void main() {\n"
            "    ivec2 gid = ivec2(gl_GlobalInvocationID.xy);\n"
            "    ivec2 lid = ivec2(gl_LocalInvocationID.xy);\n"
            "    ivec2 sz = imageSize(u_src);\n"
            "    s_tile[lid.y][lid.x + 2] = imageLoad(u_src, clamp(gid, ivec2(0), sz - 1));\n"
            "    if (lid.x < 2) {\n"
            "        s_tile[lid.y][lid.x] = imageLoad(u_src, clamp(gid - ivec2(2, 0), ivec2(0), sz - 1));\n"
            "        s_tile[lid.y][lid.x + 10] = imageLoad(u_src, clamp(gid + ivec2(8, 0), ivec2(0), sz - 1));\n"
            "    }\n"
            "    barrier();\n"
            "    vec4 acc = s_tile[lid.y][lid.x + 0] * 0.0625 + s_tile[lid.y][lid.x + 1] * 0.25 +\n"
            "               s_tile[lid.y][lid.x + 2] * 0.375  + s_tile[lid.y][lid.x + 3] * 0.25 +\n"
            "               s_tile[lid.y][lid.x + 4] * 0.0625;\n"
            "    imageStore(u_dst, gid, acc);\n"
            "}\n");
        std::vector<uint8_t> src(W * H * 4, 0), dst(W * H * 4, 0);
        for (uint32_t y = 0; y < H; ++y)
            for (uint32_t x = 0; x < W; ++x) {
                const uint8_t v = (x >= 24 && x < 40) ? 240 : 16;
                src[(y * W + x) * 4 + 0] = v;
                src[(y * W + x) * 4 + 1] = static_cast<uint8_t>((y * 4) & 0xff);
                src[(y * W + x) * 4 + 2] = 128;
                src[(y * W + x) * 4 + 3] = 255;
            }
        GLuint tex[2] = {};
        glGenTextures(2, tex);
        for (int i = 0; i < 2; ++i) {
            glBindTexture(GL_TEXTURE_2D, tex[i]);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, W, H, 0, GL_RGBA, GL_UNSIGNED_BYTE, i == 0 ? src.data() : nullptr);
        }
        glBindImageTexture(0, tex[0], 0, GL_FALSE, 0, GL_READ_ONLY, GL_RGBA8);
        glBindImageTexture(1, tex[1], 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA8);
        glUseProgram(blur_p);
        const double t0 = now_us();
        glDispatchCompute(W / 8, H / 8, 1);
        glMemoryBarrier(GL_SHADER_IMAGE_ACCESS_BARRIER_BIT | GL_TEXTURE_UPDATE_BARRIER_BIT);
        flush_cs();
        const double t1 = now_us();
        glBindTexture(GL_TEXTURE_2D, tex[1]);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, dst.data());
        bool blur_ok = true;
        const float wts[5] = {0.0625f, 0.25f, 0.375f, 0.25f, 0.0625f};
        for (uint32_t y = 0; y < H; ++y) {
            for (uint32_t x = 0; x < W; ++x) {
                float ref[4] = {};
                for (int k = -2; k <= 2; ++k) {
                    const uint32_t sx = static_cast<uint32_t>(std::clamp(int(x) + k, 0, int(W) - 1));
                    for (int c = 0; c < 4; ++c) ref[c] += (src[(y * W + sx) * 4 + c] / 255.0f) * wts[k + 2];
                }
                for (int c = 0; c < 4; ++c) {
                    const int exp = static_cast<int>(ref[c] * 255.0f + 0.5f);
                    if (std::abs(int(dst[(y * W + x) * 4 + c]) - exp) > 1) blur_ok = false;
                }
            }
        }
        CHECK(blur_ok);
        if (bench) std::printf("browser compute Gaussian blur (shared+barrier RGBA8 64x64): %.1f us\n", t1 - t0);

        // 5b: YUV420 (3x R8 image2D) -> RGBA8 compute conversion
        const GLuint yuv_p = compute_program(
            CS IMAGES
            "layout(local_size_x = 8, local_size_y = 8) in;\n"
            "layout(r8, binding = 0) readonly uniform image2D u_y;\n"
            "layout(r8, binding = 1) readonly uniform image2D u_u;\n"
            "layout(r8, binding = 2) readonly uniform image2D u_v;\n"
            "layout(rgba8, binding = 3) writeonly uniform image2D u_out;\n"
            "void main() {\n"
            "    ivec2 p = ivec2(gl_GlobalInvocationID.xy);\n"
            "    float y = imageLoad(u_y, p).r;\n"
            "    float u = imageLoad(u_u, p / 2).r - 0.5;\n"
            "    float v = imageLoad(u_v, p / 2).r - 0.5;\n"
            "    vec3 rgb = clamp(vec3(y + 1.402 * v, y - 0.344136 * u - 0.714136 * v, y + 1.772 * u), 0.0, 1.0);\n"
            "    imageStore(u_out, p, vec4(rgb, 1.0));\n"
            "}\n");
        std::vector<uint8_t> py(W * H, 128), pu((W / 2) * (H / 2), 128), pv((W / 2) * (H / 2), 200);
        GLuint ytex[4] = {};
        glGenTextures(4, ytex);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        auto mk_r8 = [](GLuint id, uint32_t w, uint32_t h, const uint8_t* data) {
            glBindTexture(GL_TEXTURE_2D, id);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, w, h, 0, GL_RED, GL_UNSIGNED_BYTE, data);
        };
        mk_r8(ytex[0], W, H, py.data());
        mk_r8(ytex[1], W / 2, H / 2, pu.data());
        mk_r8(ytex[2], W / 2, H / 2, pv.data());
        glBindTexture(GL_TEXTURE_2D, ytex[3]);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, W, H, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glBindImageTexture(0, ytex[0], 0, GL_FALSE, 0, GL_READ_ONLY, GL_R8);
        glBindImageTexture(1, ytex[1], 0, GL_FALSE, 0, GL_READ_ONLY, GL_R8);
        glBindImageTexture(2, ytex[2], 0, GL_FALSE, 0, GL_READ_ONLY, GL_R8);
        glBindImageTexture(3, ytex[3], 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA8);
        glUseProgram(yuv_p);
        glDispatchCompute(W / 8, H / 8, 1);
        glMemoryBarrier(GL_SHADER_IMAGE_ACCESS_BARRIER_BIT | GL_TEXTURE_UPDATE_BARRIER_BIT);
        flush_cs();
        glBindTexture(GL_TEXTURE_2D, ytex[3]);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, dst.data());
        // y=128/255=0.502, u=128/255-0.5=0.002, v=200/255-0.5=0.284 -> R~0.900 (230), G~0.298 (76), B~0.505 (129)
        CHECK(std::abs(int(dst[0]) - 230) <= 2 && std::abs(int(dst[1]) - 76) <= 2 &&
              std::abs(int(dst[2]) - 129) <= 2 && dst[3] == 255);
        CHECK(std::memcmp(dst.data(), dst.data() + (W * H - 1) * 4, 4) == 0);

        for (GLuint u = 0; u < 4; ++u) glBindImageTexture(u, 0, 0, GL_FALSE, 0, GL_READ_ONLY, GL_R8);
        glUseProgram(0);
        glDeleteProgram(blur_p);
        glDeleteProgram(yuv_p);
        glDeleteTextures(2, tex);
        glDeleteTextures(4, ytex);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    }

    CHECK(take_err() == GL_NO_ERROR);
}
