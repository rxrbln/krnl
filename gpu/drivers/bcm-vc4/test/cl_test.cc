// Host test of the VideoCore IV control list packets and memory layouts against those of Mesa
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-vc4/cl.h"
#include "drivers/bcm-vc4/tiling.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
} // namespace usr

using namespace fb::vc4;

namespace {

int g_fail = 0;
unsigned long long g_checks = 0;
#define CHECK(c, ...) \
    do { \
        ++g_checks; \
        if (!(c) && ++g_fail <= 40) std::printf("FAIL %s:%d: %s: ", __FILE__, __LINE__, #c), std::printf("" __VA_ARGS__), std::printf("\n"); \
    } while (0)

std::mt19937 rng(1);
uint32_t bits(uint32_t n) { return n == 32 ? uint32_t(rng()) : uint32_t(rng()) & ((1u << n) - 1); }
float real() { return float(int32_t(rng()) >> 8) / 4096.0f; }

#ifdef VC4_MESA_CHECK
#define restrict __restrict
typedef uint32_t __gen_address_type;
typedef void __gen_user_data;
#define __gen_address_offset(a) (*(a))
#define __gen_emit_reloc(data, reloc) ((void)(data), (void)(reloc))
#include "v3d_packet_v21_pack.h"

using cl::List;

void same(const List& l, const uint8_t* want, uint32_t n, const char* what) {
    CHECK(l.ok() && l.size() == n, "%s: %u bytes, Mesa %u", what, l.size(), n);
    if (l.size() != n) return;
    for (uint32_t i = 0; i < n; ++i) CHECK(l.data()[i] == want[i], "%s byte %u: %02x, Mesa %02x", what, i, l.data()[i], want[i]);
    if (l.size()) CHECK(cl::length(l.data()[0]) == n, "%s: length of the decoder", what);
}
// PACKET(name, assignments to v): fills Mesa's struct and compares with the list l
#define PACKET(name, ...) \
    do { \
        struct V3D21_##name v = {V3D21_##name##_header}; \
        __VA_ARGS__; \
        uint8_t b[V3D21_##name##_length] = {}; \
        V3D21_##name##_pack(nullptr, b, &v); \
        same(l, b, sizeof b, #name); \
        l.clear(); \
    } while (0)

void packets() {
    List l;
    cl::simple(l, cl::kFlush); PACKET(FLUSH);
    cl::simple(l, cl::kFlushAllState); PACKET(FLUSH_ALL_STATE);
    cl::simple(l, cl::kStartTileBinning); PACKET(START_TILE_BINNING);
    cl::simple(l, cl::kIncrementSemaphore); PACKET(INCREMENT_SEMAPHORE);
    cl::simple(l, cl::kWaitSemaphore); PACKET(WAIT_ON_SEMAPHORE);
    cl::simple(l, cl::kReturn); PACKET(RETURN_FROM_SUB_LIST);
    cl::simple(l, cl::kStoreMs); PACKET(STORE_MULTI_SAMPLE_RESOLVED_TILE_COLOR_BUFFER);
    cl::simple(l, cl::kStoreMsEof); PACKET(STORE_MULTI_SAMPLE_RESOLVED_TILE_COLOR_BUFFER_AND_EOF);
    for (int n = 0; n < 400; ++n) {
        const uint32_t a = bits(32), c = bits(32), z = bits(24), s = bits(8), w = bits(11) + 1, h = bits(11) + 1;
        const uint32_t tx = bits(8), ty = bits(8);
        cl::branch_sub_list(l, a);
        PACKET(BRANCH_TO_SUB_LIST, v.address = a);
        cl::binning_config(l, a & ~0xfffu, z & ~0xffu, c & ~15u, tx, ty);
        PACKET(TILE_BINNING_MODE_CONFIGURATION, v.tile_allocation_memory_address = a & ~0xfffu, v.tile_allocation_memory_size = z & ~0xffu,
               v.tile_state_data_array_address = c & ~15u, v.width_in_tiles = tx, v.height_in_tiles = ty, v.auto_initialise_tile_state_data_array = true,
               v.tile_allocation_initial_block_size = 0, v.tile_allocation_block_size = 2);
        const bool r565 = bits(1), eof = bits(1);
        const auto mem = cl::MemFormat(bits(32) % 3);
        cl::rendering_config(l, a & ~15u, w, h, r565, mem);
        PACKET(TILE_RENDERING_MODE_CONFIGURATION, v.memory_address = a & ~15u, v.width_pixels = w, v.height_pixels = h,
               v.non_hdr_frame_buffer_color_format = r565 ? 2 : 1, v.memory_format = mem);
        cl::clear_colors(l, c, z, s);
        PACKET(CLEAR_COLORS, v.clear_color = uint64_t{c} << 32 | c, v.clear_zs = z, v.clear_stencil = s);
        cl::tile_coordinates(l, tx, ty);
        PACKET(TILE_COORDINATES, v.tile_column_number = tx, v.tile_row_number = ty);
        const auto buf = cl::Buffer(bits(32) % 5);
        const auto px = cl::PixelFormat(bits(32) % 3);
        const uint32_t keep = bits(3) << 13;
        cl::store_general(l, buf, mem, px, a & ~15u, keep, eof);
        PACKET(STORE_TILE_BUFFER_GENERAL, v.memory_base_address_of_frame_tile_dump_buffer = a & ~15u, v.last_tile_of_frame = eof, v.buffer_to_store = buf,
               v.format = mem, v.pixel_color_format = px, v.disable_color_buffer_clear_on_store_dump = keep & cl::kNoClearColor,
               v.disable_z_stencil_buffer_clear_on_store_dump = keep & cl::kNoClearZs, v.disable_vg_mask_buffer_clear_on_store_dump = keep & cl::kNoClearVg);
        cl::load_general(l, buf, mem, px, a & ~15u);
        PACKET(LOAD_TILE_BUFFER_GENERAL, v.memory_base_address_of_frame_tile_dump_buffer = a & ~15u, v.buffer_to_store = buf, v.format = mem, v.pixel_color_format = px);
        cl::prim_list_format(l);
        PACKET(PRIMITIVE_LIST_FORMAT, v.data_type = 1, v.primitive_type = 2);
        const auto prim = cl::Prim(bits(32) % 7);
        cl::indexed_prims(l, prim, eof, c, a, z);
        PACKET(INDEXED_PRIMITIVE_LIST, v.primitive_mode = V3D21_Primitive(prim), v.index_type = eof, v.length = c, v.address_of_indices_list = a, v.maximum_index = z);
        cl::vertex_array(l, prim, c, a);
        PACKET(VERTEX_ARRAY_PRIMITIVES, v.primitive_mode = V3D21_Primitive(prim), v.length = c, v.index_of_first_vertex = a);
        const uint32_t attribs = bits(3) + 1;
        cl::gl_shader_state(l, a & ~15u, attribs);
        CHECK(l.size() == 5 && (uint32_t{l.data()[1]} | uint32_t{l.data()[2]} << 8 | uint32_t{l.data()[3]} << 16 | uint32_t{l.data()[4]} << 24) == ((a & ~15u) | (attribs & 7)),
              "shader record at %x", a);
        l.clear(), cl::gl_shader_state(l, a & 0x0ffffff0u, attribs); // Mesa has 28 bits, an offset for Linux to replace
        PACKET(GL_SHADER_STATE, v.address = a & 0x0ffffff0u, v.number_of_attribute_arrays = attribs & 7);
        cl::ConfigBits b;
        b.front = bits(1), b.back = bits(1), b.clockwise = bits(1), b.depth_offset = bits(1), b.depth_func = bits(3);
        b.z_update = bits(1), b.early_z = bits(1), b.early_z_update = bits(1);
        cl::config_bits(l, b);
        PACKET(CONFIGURATION_BITS, v.enable_forward_facing_primitive = b.front, v.enable_reverse_facing_primitive = b.back, v.clockwise_primitives = b.clockwise,
               v.enable_depth_offset = b.depth_offset, v.depth_test_function = V3D21_Compare_Function(b.depth_func), v.z_updates_enable = b.z_update,
               v.early_z_enable = b.early_z, v.early_z_updates_enable = b.early_z_update);
        const float f = real(), g = real();
        cl::flat_shade_flags(l, a); PACKET(FLAT_SHADE_FLAGS, v.flat_shading_flags = a);
        cl::point_size(l, f); PACKET(POINT_SIZE, v.point_size = f);
        cl::line_width(l, f); PACKET(LINE_WIDTH, v.line_width = f);
        cl::depth_offset(l, f, g);
        PACKET(DEPTH_OFFSET, v.depth_offset_factor = __builtin_bit_cast(uint32_t, f) >> 16, v.depth_offset_units = __builtin_bit_cast(uint32_t, g) >> 16);
        cl::clip_window(l, tx, ty, w, h);
        PACKET(CLIP_WINDOW, v.clip_window_left_pixel_coordinate = tx, v.clip_window_bottom_pixel_coordinate = ty, v.clip_window_width_in_pixels = w,
               v.clip_window_height_in_pixels = h);
        const float cx = float(int32_t(bits(15)) - 16384) / 16.0f, cy = float(int32_t(bits(15)) - 16384) / 16.0f;
        cl::viewport_offset(l, cx, cy);
        PACKET(VIEWPORT_OFFSET, v.viewport_centre_x_coordinate = cx, v.viewport_centre_y_coordinate = cy);
        cl::z_clip(l, f, g);
        PACKET(Z_MIN_AND_MAX_CLIPPING_PLANES, v.minimum_zw = f, v.maximum_zw = g);
        cl::clipper_xy(l, f, g);
        PACKET(CLIPPER_XY_SCALING, v.viewport_half_width_in_1_16th_of_pixel = f * 16.0f, v.viewport_half_height_in_1_16th_of_pixel = g * 16.0f);
        cl::clipper_z(l, f, g);
        PACKET(CLIPPER_Z_SCALE_AND_OFFSET, v.viewport_z_scale_zc_to_zs = f, v.viewport_z_offset_zc_to_zs = g);
    }
}

void records() {
    List l;
    for (int n = 0; n < 400; ++n) {
        cl::ShaderRecord r;
        r.single_threaded = bits(1), r.point_size = bits(1), r.clipping = bits(1), r.varyings = bits(8);
        r.fs = {bits(32) & ~7u, bits(32), 0, 0}, r.vs = {bits(32) & ~7u, bits(32), bits(8), bits(8)}, r.cs = {bits(32) & ~7u, bits(32), bits(8), bits(8)};
        cl::shader_record(l, r);
        struct V3D21_SHADER_RECORD v = {};
        v.fragment_shader_is_single_threaded = r.single_threaded, v.point_size_included_in_shaded_vertex_data = r.point_size, v.enable_clipping = r.clipping;
        v.fragment_shader_number_of_varyings = r.varyings, v.fragment_shader_code_address = r.fs.code, v.fragment_shader_uniforms_address = r.fs.uniforms;
        v.vertex_shader_attribute_array_select_bits = r.vs.attribs, v.vertex_shader_total_attributes_size = r.vs.attrib_bytes;
        v.vertex_shader_code_address = r.vs.code;
        v.coordinate_shader_attribute_array_select_bits = r.cs.attribs, v.coordinate_shader_total_attributes_size = r.cs.attrib_bytes;
        v.coordinate_shader_code_address = r.cs.code, v.coordinate_shader_uniforms_address = r.cs.uniforms;
        uint8_t b[V3D21_SHADER_RECORD_length] = {};
        V3D21_SHADER_RECORD_pack(nullptr, b, &v);
        // byte 20 (guide page 79, Linux vc4_validate.c:901), Mesa's XML has the field at the code address
        for (uint32_t i = 0; i < 4; ++i) b[20 + i] = uint8_t(r.vs.uniforms >> 8 * i);
        CHECK(l.size() == cl::kRecordBytes && sizeof b == cl::kRecordBytes && !std::memcmp(l.data(), b, sizeof b), "shader record");
        l.clear();
        const cl::Attrib a{bits(32), bits(8) + 1, bits(8), bits(8), bits(8)};
        cl::attrib(l, a);
        struct V3D21_ATTRIBUTE_RECORD t = {};
        t.address = a.addr, t.number_of_bytes_minus_1 = a.bytes - 1, t.stride = a.stride, t.vertex_shader_vpm_offset = a.vs_offset, t.coordinate_shader_vpm_offset = a.cs_offset;
        uint8_t c[V3D21_ATTRIBUTE_RECORD_length] = {};
        V3D21_ATTRIBUTE_RECORD_pack(nullptr, c, &t);
        CHECK(l.size() == cl::kAttribBytes && sizeof c == cl::kAttribBytes && !std::memcmp(l.data(), c, sizeof c), "attribute record");
        l.clear();
    }
}

// Mesa's copy with a box, see test/mesa_tiling.sh
extern "C" void mesa_store_tiled(void* dst, uint32_t dst_stride, void* src, uint32_t src_stride, uint8_t lt, int cpp, int x, int y, int w, int h);
extern "C" bool vc4_size_is_lt(uint32_t width, uint32_t height, int cpp);

void against_mesa(const Level& v, uint32_t cpp) {
    CHECK((v.tiling == Tiling::kLt) == vc4_size_is_lt(v.w, v.h, int(cpp)) || v.w != v.stride / cpp, "%ux%u", v.w, v.h);
    std::vector<uint8_t> rows(size_t{v.w} * v.h * cpp), a(v.bytes()), b(v.bytes());
    for (uint8_t& p : rows) p = uint8_t(rng());
    mesa_store_tiled(a.data(), v.stride, rows.data(), v.w * cpp, v.tiling == Tiling::kLt, int(cpp), 0, 0, int(v.w), int(v.h));
    copy_rect(v.tiling, b.data(), v.stride, cpp, 0, 0, v.w, v.h, rows.data(), v.w * cpp, true);
    CHECK(a == b, "%ux%u of %u bytes, tiling %d", v.w, v.h, cpp, int(v.tiling));
}
#endif

void layouts() {
    const uint32_t sizes[][2] = {{1, 1}, {16, 16}, {17, 33}, {64, 64}, {100, 60}, {128, 32}, {200, 300}, {256, 256}, {333, 77}, {640, 480}, {2048, 16}, {31, 2048}};
    for (uint32_t cpp : {1u, 2u, 4u, 8u})
        for (const auto& s : sizes) {
            uint32_t levels = 1;
            while ((s[0] > s[1] ? s[0] : s[1]) >> levels) ++levels;
            Layout l;
            CHECK(setup_layout(s[0], s[1], levels, 1, cpp, l), "%ux%u", s[0], s[1]);
            CHECK(!(l.level[0].offset & (kPage - 1)), "level 0 at %x", l.level[0].offset);
            for (uint32_t i = 0; i < levels; ++i) {
                const Level& v = l.level[i];
                CHECK(v.offset + v.bytes() <= l.bytes && (!i || v.offset + v.bytes() <= l.level[i - 1].offset), "level %u of %ux%u", i, s[0], s[1]);
                std::vector<uint8_t> rows(size_t{v.w} * v.h * cpp), t(v.bytes()), back(rows.size());
                for (uint8_t& p : rows) p = uint8_t(rng());
                copy_rect(v.tiling, t.data(), v.stride, cpp, 0, 0, v.w, v.h, rows.data(), v.w * cpp, true);
                bool match = true;
                for (uint32_t n = 0; n < 2000; ++n) {
                    const uint32_t x = uint32_t(rng()) % v.w, y = uint32_t(rng()) % v.h, at = pixel_offset(v.tiling, v.stride, cpp, x, y);
                    match = match && at + cpp <= v.bytes() && !std::memcmp(&t[at], &rows[(size_t{y} * v.w + x) * cpp], cpp);
                }
                CHECK(match, "pixel_offset of level %u of %ux%u, %u bytes", i, s[0], s[1], cpp);
                // part by part
                const uint32_t x = uint32_t(rng()) % v.w, y = uint32_t(rng()) % v.h, w = 1 + uint32_t(rng()) % (v.w - x), h = 1 + uint32_t(rng()) % (v.h - y);
                copy_rect(v.tiling, t.data(), v.stride, cpp, x, y, w, h, back.data() + (size_t{y} * v.w + x) * cpp, v.w * cpp, false);
                match = true;
                for (uint32_t q = 0; q < v.h; ++q)
                    for (uint32_t p = 0; p < v.w; ++p) {
                        const bool in = p >= x && p < x + w && q >= y && q < y + h;
                        for (uint32_t c = 0; c < cpp; ++c) {
                            const size_t k = (size_t{q} * v.w + p) * cpp + c;
                            match = match && back[k] == (in ? rows[k] : 0);
                        }
                    }
                CHECK(match, "rectangle %u,%u %ux%u of level %u of %ux%u, %u bytes", x, y, w, h, i, s[0], s[1], cpp);
#ifdef VC4_MESA_CHECK
                against_mesa(v, cpp);
#endif
            }
        }
    Layout l;
    CHECK(!setup_layout(2049, 1, 1, 1, 4, l) && !setup_layout(16, 16, 6, 1, 4, l) && !setup_layout(0, 1, 1, 1, 4, l) && !setup_layout(16, 16, 1, 1, 3, l), "refusals");
    CHECK(setup_layout(64, 64, 7, 6, 4, l) && !(l.face_stride & (kPage - 1)) && l.bytes == 6 * l.face_stride, "cube");
}

} // namespace

int main() {
#ifdef VC4_MESA_CHECK
    packets(), records();
#endif
    layouts();
    std::printf("%s: %llu checks, %d failures\n", g_fail ? "FAIL" : "PASS", g_checks, g_fail);
    return g_fail != 0;
}
