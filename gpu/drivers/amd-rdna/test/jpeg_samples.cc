// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Generate baseline JPEGs and packed reference outputs in the current
// directory. Read raw planes so libjpeg never upsamples or converts to RGB.
#include <cassert>
#include <cstdio>
#include <initializer_list>
#include <jpeglib.h>

static constexpr unsigned width = 320, height = 240;
static JSAMPLE samples[3][height][width];

static void generate(unsigned format) {
    const bool mono = format == 400;
    const unsigned dx = format == 420 || format == 422 ? 2 : 1;
    const unsigned dy = format == 420 || format == 440 ? 2 : 1;
    char name[32];
    std::snprintf(name, sizeof(name), "j%u.jpg", format);
    auto* file = std::fopen(name, "wb");
    assert(file);
    jpeg_compress_struct c{};
    jpeg_error_mgr error{};
    c.err = jpeg_std_error(&error);
    jpeg_create_compress(&c);
    jpeg_stdio_dest(&c, file);
    c.image_width = width;
    c.image_height = height;
    c.input_components = mono ? 1 : 3;
    c.in_color_space = mono ? JCS_GRAYSCALE : JCS_RGB;
    jpeg_set_defaults(&c);
    jpeg_set_quality(&c, 91, true);
    c.comp_info[0].h_samp_factor = dx;
    c.comp_info[0].v_samp_factor = dy;
    jpeg_start_compress(&c, true);
    for (unsigned y = 0; y < height; ++y) {
        JSAMPLE pixels[3 * width];
        for (unsigned x = 0; x < width; ++x) {
            if (mono) pixels[x] = (x + y) * 5 / 3;
            else {
                pixels[3*x] = x;
                pixels[3*x+1] = y;
                pixels[3*x+2] = (x / 32 + y / 24) * 23;
            }
        }
        JSAMPROW row = pixels;
        jpeg_write_scanlines(&c, &row, 1);
    }
    jpeg_finish_compress(&c);
    jpeg_destroy_compress(&c);
    assert(!std::fclose(file));

    file = std::fopen(name, "rb");
    assert(file);
    jpeg_decompress_struct d{};
    d.err = jpeg_std_error(&error);
    jpeg_create_decompress(&d);
    jpeg_stdio_src(&d, file);
    jpeg_read_header(&d, true);
    d.raw_data_out = true;
    jpeg_start_decompress(&d);
    for (unsigned y = 0; y < height; y += 8 * dy) {
        JSAMPROW rows[3][16];
        JSAMPARRAY planes[3] = {rows[0], rows[1], rows[2]};
        for (int k = 0; k < d.num_components; ++k)
            for (unsigned j = 0; j < 8 * (k ? 1 : dy); ++j)
                rows[k][j] = samples[k][y / (k ? dy : 1) + j];
        assert(jpeg_read_raw_data(&d, planes, 8 * dy) == 8 * dy);
    }
    jpeg_finish_decompress(&d);
    jpeg_destroy_decompress(&d);
    std::fclose(file);

    std::snprintf(name, sizeof(name), "j%u.raw", format);
    file = std::fopen(name, "wb");
    assert(file);
    if (format != 422) std::fwrite(samples[0], 1, width * height, file);
    if (dx == 2) {
        // NV12 interleaves chroma only. YUYV alternates luma and chroma.
        for (unsigned y = 0; y < height / dy; ++y) {
            for (unsigned x = 0; x < width; ++x) {
                if (format == 422) std::fputc(samples[0][y][x], file);
                std::fputc(samples[1 + x % 2][y][x / 2], file);
            }
        }
    } else if (!mono) {
        for (unsigned k = 1; k < 3; ++k) std::fwrite(samples[k], 1, width * height / dy, file);
    }
    assert(!std::ferror(file) && !std::fclose(file));
}

int main() {
    for (auto format : {400, 420, 422, 440, 444}) generate(format);
}
