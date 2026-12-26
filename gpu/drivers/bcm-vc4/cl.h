// VideoCore IV control list packets and shader records
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "core/vec.h"

// Packet numbers and fields of section 9 of the VideoCore IV 3D Architecture Reference Guide (pages 65 - 81), compared
// in test/cl_test.cc with Mesa src/broadcom/cle/vc4_packet.xml. All fields are little endian and unaligned.
namespace fb::vc4::cl {

enum Op : uint8_t {
    kHalt = 0, kNop = 1, kFlush = 4, kFlushAllState = 5, kStartTileBinning = 6, kIncrementSemaphore = 7, kWaitSemaphore = 8,
    kBranch = 16, kBranchSubList = 17, kReturn = 18,
    kStoreMs = 24, kStoreMsEof = 25, kStoreFull = 26, kLoadFull = 27, kStoreGeneral = 28, kLoadGeneral = 29,
    kIndexedPrimList = 32, kVertexArrayPrims = 33, kPrimListFormat = 56,
    kGlShaderState = 64, kNvShaderState = 65, kVgShaderState = 66,
    kConfigBits = 96, kFlatShadeFlags = 97, kPointSize = 98, kLineWidth = 99, kRhtX = 100, kDepthOffset = 101, kClipWindow = 102,
    kViewportOffset = 103, kZClip = 104, kClipperXy = 105, kClipperZ = 106,
    kBinningConfig = 112, kRenderingConfig = 113, kClearColors = 114, kTileCoordinates = 115,
};

// Bytes of a packet with its number, 0: unknown
constexpr uint32_t length(uint8_t op) {
    switch (op) {
    case kHalt: case kNop: case kFlush: case kFlushAllState: case kStartTileBinning: case kIncrementSemaphore: case kWaitSemaphore:
    case kReturn: case kStoreMs: case kStoreMsEof:
        return 1;
    case kPrimListFormat: return 2;
    case kTileCoordinates: return 3;
    case kConfigBits: return 4;
    case kBranch: case kBranchSubList: case kStoreFull: case kLoadFull: case kGlShaderState: case kNvShaderState: case kVgShaderState:
    case kFlatShadeFlags: case kPointSize: case kLineWidth: case kDepthOffset: case kViewportOffset:
        return 5;
    case kRhtX: return 3;
    case kStoreGeneral: case kLoadGeneral: return 7;
    case kClipWindow: case kZClip: case kClipperXy: case kClipperZ: return 9;
    case kVertexArrayPrims: return 10;
    case kRenderingConfig: return 11;
    case kIndexedPrimList: case kClearColors: return 14;
    case kBinningConfig: return 16;
    default: return 0;
    }
}

// Bytes in GPU order, built in memory of the CPU and copied as a whole. Failure is sticky.
class List {
public:
    void u8(uint32_t v) { ok_ = ok_ && b_.push(static_cast<uint8_t>(v)); }
    void u16(uint32_t v) { u8(v & 0xffu), u8(v >> 8 & 0xffu); }
    void u32(uint32_t v) { u16(v & 0xffffu), u16(v >> 16); }
    void f32(float f) { u32(__builtin_bit_cast(uint32_t, f)); }
    bool ok() const { return ok_; }
    uint32_t size() const { return static_cast<uint32_t>(b_.size()); }
    const uint8_t* data() const { return b_.data(); }
    void clear() { b_.clear(), ok_ = true; }

private:
    gpu::Vec<uint8_t> b_;
    bool ok_ = true;
};

enum MemFormat : uint8_t { kRaster = 0, kT = 1, kLt = 2 };
enum PixelFormat : uint8_t { kRgba8888 = 0, k565Dithered = 1, k565 = 2 }; // of loads and stores of the tile buffer
enum Buffer : uint8_t { kNone = 0, kColor = 1, kZs = 2, kZ = 3, kVgMask = 4 };
// Load and store general
constexpr uint32_t kNoClearColor = 1u << 13, kNoClearZs = 1u << 14, kNoClearVg = 1u << 15; // stores: keep the tile buffer
constexpr uint32_t kIoEof = 1u << 3; // of the address

inline void simple(List& l, Op op) { l.u8(op); }

// Tiles are 64 x 64 without multisampling. The binner sets up the tile state itself.
inline void binning_config(List& l, uint32_t alloc, uint32_t alloc_bytes, uint32_t state, uint32_t tiles_x, uint32_t tiles_y) {
    constexpr uint32_t kAutoInit = 1u << 2, kInitial32 = 0u << 3, kBlock128 = 2u << 5;
    l.u8(kBinningConfig), l.u32(alloc), l.u32(alloc_bytes), l.u32(state), l.u8(tiles_x), l.u8(tiles_y);
    l.u8(kAutoInit | kInitial32 | kBlock128);
}
// fmt 1: RGBA8888, 2: BGR565 (page 76)
inline void rendering_config(List& l, uint32_t addr, uint32_t width, uint32_t height, bool rgb565, MemFormat mem) {
    l.u8(kRenderingConfig), l.u32(addr), l.u16(width), l.u16(height), l.u16((rgb565 ? 2u : 1u) << 2 | uint32_t{mem} << 6);
}
inline void clear_colors(List& l, uint32_t color, uint32_t z24, uint32_t stencil) {
    l.u8(kClearColors), l.u32(color), l.u32(color), l.u32(z24 & 0xffffffu), l.u8(stencil);
}
inline void tile_coordinates(List& l, uint32_t x, uint32_t y) { l.u8(kTileCoordinates), l.u8(x), l.u8(y); }
inline void branch_sub_list(List& l, uint32_t addr) { l.u8(kBranchSubList), l.u32(addr); }

inline void store_general(List& l, Buffer b, MemFormat mem, PixelFormat px, uint32_t addr, uint32_t keep, bool eof) {
    l.u8(kStoreGeneral), l.u16(uint32_t{b} | uint32_t{mem} << 4 | uint32_t{px} << 8 | keep), l.u32(addr | (eof ? kIoEof : 0u));
}
inline void load_general(List& l, Buffer b, MemFormat mem, PixelFormat px, uint32_t addr) {
    l.u8(kLoadGeneral), l.u16(uint32_t{b} | uint32_t{mem} << 4 | uint32_t{px} << 8), l.u32(addr);
}

enum Prim : uint8_t { kPoints = 0, kLines = 1, kLineLoop = 2, kLineStrip = 3, kTris = 4, kTriStrip = 5, kTriFan = 6 };

// Lists of 16-bit indices of triangles, what the binner compresses to first
inline void prim_list_format(List& l) { l.u8(kPrimListFormat), l.u8(1u << 4 | 2u); }
inline void indexed_prims(List& l, Prim p, bool index16, uint32_t count, uint32_t addr, uint32_t max_index) {
    l.u8(kIndexedPrimList), l.u8(uint32_t{p} | (index16 ? 1u << 4 : 0u)), l.u32(count), l.u32(addr), l.u32(max_index);
}
inline void vertex_array(List& l, Prim p, uint32_t count, uint32_t first) {
    l.u8(kVertexArrayPrims), l.u8(p), l.u32(count), l.u32(first);
}
// record: 16-byte aligned, attribs 1 - 8
inline void gl_shader_state(List& l, uint32_t record, uint32_t attribs) { l.u8(kGlShaderState), l.u32(record | (attribs & 7u)); }

struct ConfigBits { // page 75
    bool front = true, back = true, clockwise = false, depth_offset = false;
    uint32_t depth_func = 7;
    bool z_update = false, early_z = false, early_z_update = false;
};
inline void config_bits(List& l, const ConfigBits& c) {
    l.u8(kConfigBits);
    l.u8(uint32_t{c.front} | uint32_t{c.back} << 1 | uint32_t{c.clockwise} << 2 | uint32_t{c.depth_offset} << 3);
    l.u8(c.depth_func << 4 | uint32_t{c.z_update} << 7);
    l.u8(uint32_t{c.early_z} | uint32_t{c.early_z_update} << 1);
}
inline void flat_shade_flags(List& l, uint32_t varyings) { l.u8(kFlatShadeFlags), l.u32(varyings); }
inline void point_size(List& l, float v) { l.u8(kPointSize), l.f32(v); }
inline void line_width(List& l, float v) { l.u8(kLineWidth), l.f32(v); }
// The upper halves of the floats
inline void depth_offset(List& l, float factor, float units) {
    l.u8(kDepthOffset), l.u16(__builtin_bit_cast(uint32_t, factor) >> 16), l.u16(__builtin_bit_cast(uint32_t, units) >> 16);
}
inline void clip_window(List& l, uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    l.u8(kClipWindow), l.u16(x), l.u16(y), l.u16(w), l.u16(h);
}
// Centre in pixels, s12.4 in the packet
inline void viewport_offset(List& l, float cx, float cy) {
    auto fix = [](float v) { return static_cast<uint32_t>(static_cast<int32_t>(v * 16.0f + (v < 0 ? -0.5f : 0.5f))) & 0xffffu; };
    l.u8(kViewportOffset), l.u16(fix(cx)), l.u16(fix(cy));
}
inline void z_clip(List& l, float zmin, float zmax) { l.u8(kZClip), l.f32(zmin), l.f32(zmax); }
inline void clipper_xy(List& l, float half_w, float half_h) { l.u8(kClipperXy), l.f32(half_w * 16.0f), l.f32(half_h * 16.0f); }
inline void clipper_z(List& l, float scale, float offset) { l.u8(kClipperZ), l.f32(scale), l.f32(offset); }

// GL shader state record (page 80)
struct Stage {
    uint32_t code = 0, uniforms = 0;
    uint32_t attribs = 0, attrib_bytes = 0; // vertex and coordinate shaders: mask of the records used, VPM bytes
};
struct ShaderRecord {
    bool single_threaded = true, point_size = false, clipping = true;
    uint32_t varyings = 0;
    Stage fs, vs, cs;
};
constexpr uint32_t kRecordBytes = 36, kAttribBytes = 8, kRecordAlign = 16;
inline void shader_record(List& l, const ShaderRecord& r) {
    l.u16(uint32_t{r.single_threaded} | uint32_t{r.point_size} << 1 | uint32_t{r.clipping} << 2);
    l.u8(0), l.u8(r.varyings), l.u32(r.fs.code), l.u32(r.fs.uniforms); // the uniform counts are not used (page 80)
    const Stage* stages[2] = {&r.vs, &r.cs};
    for (const Stage* s : stages) l.u16(0), l.u8(s->attribs), l.u8(s->attrib_bytes), l.u32(s->code), l.u32(s->uniforms);
}
struct Attrib {
    uint32_t addr = 0, bytes = 4, stride = 0;
    uint32_t vs_offset = 0, cs_offset = 0; // bytes in the VPM
};
inline void attrib(List& l, const Attrib& a) {
    l.u32(a.addr), l.u8(a.bytes - 1), l.u8(a.stride), l.u8(a.vs_offset), l.u8(a.cs_offset);
}

// One line of text for the packet at p, 0-terminated; for hang reports
void dump_packet(const uint8_t* p, char* out, size_t cap);

} // namespace fb::vc4::cl
